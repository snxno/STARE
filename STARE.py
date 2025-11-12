from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import cv2
import serial
import serial.tools.list_ports
from picamera2 import Picamera2

DEFAULT_FRAME_SIZE = (640, 480)
DEFAULT_CASCADE = "/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml"
PREFERRED_PORTS = (
    "/dev/ttyACM0",
    "/dev/ttyACM1",
    "/dev/ttyUSB0",
    "/dev/ttyUSB1",
    "/dev/ttyAMA0",
    "/dev/ttyAMA1",
)

STEPPER_STEPS_PER_REV = 200
PAN_MICROSTEPS = 32
TILT_MICROSTEPS = 32
PAN_GEAR_RATIO = 1.0
TILT_GEAR_RATIO = 1.0
PAN_MAX_DEG = 60.0
TILT_MAX_DEG = 23.0


def clamp(value: float, lower: float = -1.0, upper: float = 1.0) -> float:
    return max(lower, min(upper, value))


def list_serial_ports() -> Tuple[str, ...]:
    ports = []
    for port in serial.tools.list_ports.comports():
        if any(tag in port.device for tag in ("USB", "ACM", "AMA")):
            ports.append(port.device)
    return tuple(sorted(set(ports)))


def auto_detect_port(explicit: Optional[str]) -> str:
    if explicit:
        return explicit

    candidates = list_serial_ports()
    for preferred in PREFERRED_PORTS:
        if preferred in candidates:
            return preferred
    if not candidates:
        raise RuntimeError("No USB serial devices detected. Pass --serial-port explicitly.")
    if len(candidates) > 1:
        raise RuntimeError(
            "Multiple USB serial devices found. Pick one with --serial-port: "
            + ", ".join(candidates)
        )
    return candidates[0]


def pick_primary_face(faces: Sequence[Tuple[int, int, int, int]]) -> Optional[Tuple[int, int, int, int]]:
    if faces is None or len(faces) == 0:
        return None
    return max(faces, key=lambda rect: rect[2] * rect[3])


def compute_pan_tilt(
    frame_width: int,
    frame_height: int,
    face_rect: Tuple[int, int, int, int],
    deadzone: float,
) -> Tuple[float, float]:
    x, y, w, h = face_rect
    cx = x + w / 2.0
    cy = y + h / 2.0
    dx = (cx - frame_width / 2.0) / (frame_width / 2.0)
    dy = (cy - frame_height / 2.0) / (frame_height / 2.0)

    def apply_deadzone(value: float) -> float:
        if abs(value) <= deadzone:
            return 0.0
        sign = math.copysign(1.0, value)
        adjusted = (abs(value) - deadzone) / (1.0 - deadzone)
        return clamp(adjusted) * sign

    return apply_deadzone(dx), apply_deadzone(dy)


def steps_per_degree(gear_ratio: float, microsteps: int) -> float:
    return STEPPER_STEPS_PER_REV * gear_ratio * microsteps / 360.0


def annotate_frame(
    frame_bgr,
    faces: Sequence[Tuple[int, int, int, int]],
    pan: float,
    tilt: float,
    face_detected: bool,
) -> None:
    for (x, y, w, h) in faces:
        cv2.rectangle(frame_bgr, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(frame_bgr, "Face", (x, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    label = "TRACK" if face_detected else "NOFACE"
    color = (0, 255, 0) if face_detected else (0, 0, 255)
    cv2.putText(
        frame_bgr,
        f"{label} pan={pan:+.2f} tilt={tilt:+.2f}",
        (10, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        color,
        2,
    )


class SerialBridge:
    def __init__(self, port: str, baudrate: int, timeout: float, min_interval: float) -> None:
        self._serial = serial.Serial(port=port, baudrate=baudrate, timeout=timeout)
        self._rx_buffer = bytearray()
        self._last_payload: Optional[str] = None
        self._last_send = 0.0
        self._min_interval = min_interval

    def __enter__(self) -> "SerialBridge":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        if self._serial and self._serial.is_open:
            self._serial.close()

    def reset_line(self) -> None:
        self._serial.setDTR(False)
        time.sleep(1.0)
        self._serial.reset_input_buffer()
        self._serial.setDTR(True)
        time.sleep(1.5)

    def verify_link(self) -> None:
        for value in (b"1", b"0"):
            self._serial.write(value)
            self._wait_for_ack()
        print("Serial self-test completed successfully.")
        self._serial.timeout = 0.0

    def _wait_for_ack(self, timeout: float = 2.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._serial.read() == b"A":
                return
        raise TimeoutError("Timed out waiting for acknowledgement from ESP32.")

    def _send_payload(self, payload: str, *, force: bool = False) -> None:
        now = time.monotonic()
        if not force:
            if payload == self._last_payload and now - self._last_send < self._min_interval:
                return
            if now - self._last_send < self._min_interval:
                return
        self._serial.write(payload.encode("ascii"))
        self._last_payload = payload
        self._last_send = now

    def send_steps(self, pan_steps: int, tilt_steps: int) -> None:
        payload = f"STEPS,{pan_steps},{tilt_steps}\n"
        self._send_payload(payload)

    def send_noface(self) -> None:
        self._send_payload("NOFACE\n", force=True)

    def drain(self) -> None:
        available = self._serial.in_waiting
        if not available:
            return
        data = self._serial.read(available)
        if not data:
            return
        self._rx_buffer.extend(data)
        self._consume_ack_prefix()
        while True:
            newline_index = self._rx_buffer.find(b"\n")
            if newline_index == -1:
                break
            line = self._rx_buffer[:newline_index]
            del self._rx_buffer[: newline_index + 1]
            text = line.decode("utf-8", errors="ignore").strip()
            if text:
                print(f"[ESP32] {text}")
            self._consume_ack_prefix()

    def _consume_ack_prefix(self) -> None:
        while self._rx_buffer[:1] == b"A":
            del self._rx_buffer[0]
            print("[ESP32] ACK")


def configure_camera(frame_size: Tuple[int, int]) -> Picamera2:
    camera = Picamera2()
    config = camera.create_preview_configuration(main={"size": frame_size, "format": "RGB888"})
    camera.configure(config)
    camera.start()
    return camera


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Picamera-based face tracker for the pan/tilt turret.")
    parser.add_argument("--serial-port", help="Serial device for the ESP32 (auto-detect if omitted).")
    parser.add_argument("--baudrate", type=int, default=115200, help="Serial baudrate (default: 115200).")
    parser.add_argument("--timeout", type=float, default=0.5, help="Serial read timeout in seconds.")
    parser.add_argument("--send-interval", type=float, default=0.1, help="Seconds between serial packets.")
    parser.add_argument("--step-threshold", type=int, default=4, help="Minimum step delta before sending a new STEPS command.")
    parser.add_argument("--deadzone", type=float, default=0.05, help="Normalized deadzone radius around center.")
    parser.add_argument("--frame-width", type=int, default=DEFAULT_FRAME_SIZE[0], help="Camera frame width.")
    parser.add_argument("--frame-height", type=int, default=DEFAULT_FRAME_SIZE[1], help="Camera frame height.")
    parser.add_argument("--cascade", default=DEFAULT_CASCADE, help="Path to Haar cascade classifier.")
    parser.add_argument("--no-display", action="store_true", help="Disable the OpenCV preview window.")
    parser.add_argument("--skip-handshake", action="store_true", help="Skip the 1/0 serial self-test.")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    frame_size = (args.frame_width, args.frame_height)
    display = not args.no_display

    try:
        port = auto_detect_port(args.serial_port)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 2

    face_cascade = cv2.CascadeClassifier(args.cascade)
    if face_cascade.empty():
        print(f"Error: Could not load face cascade classifier at {args.cascade}", file=sys.stderr)
        return 2

    picam2 = configure_camera(frame_size)

    print(f"Streaming STEPS commands on {port} @ {args.baudrate} baud. Press 'q' to quit.")

    try:
        with SerialBridge(port, args.baudrate, args.timeout, args.send_interval) as serial_bridge:
            if not args.skip_handshake:
                try:
                    serial_bridge.reset_line()
                    serial_bridge.verify_link()
                except TimeoutError as exc:
                    print(f"Error: serial self-test failed: {exc}", file=sys.stderr)
                    return 3

            last_display = time.monotonic()
            pan_steps_per_deg = steps_per_degree(PAN_GEAR_RATIO, PAN_MICROSTEPS)
            tilt_steps_per_deg = steps_per_degree(TILT_GEAR_RATIO, TILT_MICROSTEPS)
            last_command_was_noface = False
            current_pan = 0.0
            current_tilt = 0.0
            current_pan_steps = 0
            current_tilt_steps = 0
            face_detected = False
            last_sent_pan_steps = 0
            last_sent_tilt_steps = 0
            while True:
                frame = picam2.capture_array()
                frame_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
                faces = face_cascade.detectMultiScale(gray, scaleFactor=1.1, minNeighbors=5, minSize=(30, 30))

                primary = pick_primary_face(faces)
                if primary is not None:
                    height, width = frame_bgr.shape[:2]
                    pan, tilt = compute_pan_tilt(width, height, primary, args.deadzone)
                    face_detected = True
                    current_pan = pan
                    current_tilt = tilt
                    pan_deg = pan * PAN_MAX_DEG
                    tilt_deg = tilt * TILT_MAX_DEG
                    current_pan_steps = int(round(pan_deg * pan_steps_per_deg))
                    current_tilt_steps = int(round(tilt_deg * tilt_steps_per_deg))
                    if (
                        abs(current_pan_steps - last_sent_pan_steps) >= args.step_threshold
                        or abs(current_tilt_steps - last_sent_tilt_steps) >= args.step_threshold
                        or last_command_was_noface
                    ):
                        serial_bridge.send_steps(current_pan_steps, current_tilt_steps)
                        last_sent_pan_steps = current_pan_steps
                        last_sent_tilt_steps = current_tilt_steps
                        last_command_was_noface = False
                else:
                    face_detected = False
                    if not last_command_was_noface:
                        serial_bridge.send_noface()
                        last_command_was_noface = True

                serial_bridge.drain()

                if display:
                    annotate_frame(frame_bgr, faces, current_pan, current_tilt, face_detected)
                    if face_detected:
                        cv2.putText(
                            frame_bgr,
                            f"Steps: pan={current_pan_steps:+d} tilt={current_tilt_steps:+d}",
                            (10, 60),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6,
                            (0, 255, 0),
                            2,
                        )
                    cv2.putText(frame_bgr, f"Faces: {len(faces)}", (10, frame_bgr.shape[0] - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                    cv2.imshow("Face Tracking", frame_bgr)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
                else:
                    now = time.monotonic()
                    if now - last_display >= 0.5:
                        last_display = now
                        label = "tracking" if face_detected else "NOFACE"
                        pan_text = f"{current_pan:+.2f}" if face_detected else "+0.00"
                        tilt_text = f"{current_tilt:+.2f}" if face_detected else "+0.00"
                        if face_detected:
                            print(
                                f"Faces: {len(faces)} | pan={pan_text} tilt={tilt_text} "
                                f"steps=({current_pan_steps:+d},{current_tilt_steps:+d}) [{label}]"
                            )
                        else:
                            print(f"Faces: {len(faces)} | pan={pan_text} tilt={tilt_text} [{label}]")
    except KeyboardInterrupt:
        print("\nStopping camera...")
    finally:
        picam2.stop()
        cv2.destroyAllWindows()
        print("Camera stopped.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
