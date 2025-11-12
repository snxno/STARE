
#!/usr/bin/env python3
"""Face-tracking serial test that emits TRACK/NOFACE commands.

This replaces the LED blink demo with something that mirrors raspi_face_tracker.py,
so the ESP32 receives the same TRACK,<pan>,<tilt> payloads the pan/tilt firmware
expects. It uses an arbitrary OpenCV camera (USB webcam, laptop camera, etc.) to
detect a face, computes normalized offsets, and streams the commands over serial.

Run ``python3 "serial test.py"`` for defaults or see ``--help`` for options.
"""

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

try:
    DEFAULT_CASCADE = cv2.data.haarcascades + "haarcascade_frontalface_default.xml"
except AttributeError:
    DEFAULT_CASCADE = "/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml"

PREFERRED_PORTS = (
    "/dev/ttyACM0",
    "/dev/ttyACM1",
    "/dev/ttyUSB0",
    "/dev/ttyUSB1",
    "/dev/ttyAMA0",
    "/dev/ttyAMA1",
)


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


@dataclass
class FaceCommand:
    pan: float
    tilt: float
    face_detected: bool

    def as_serial_payload(self) -> bytes:
        if self.face_detected:
            return f"TRACK,{self.pan:.3f},{self.tilt:.3f}\n".encode("ascii")
        return b"NOFACE\n"


class SerialFaceLink:
    def __init__(self, port: str, baudrate: int, timeout: float) -> None:
        try:
            self._serial = serial.Serial(port=port, baudrate=baudrate, timeout=timeout)
        except serial.SerialException as exc:
            raise RuntimeError(f"Failed to open serial port {port}: {exc}") from exc
        self._last_payload: Optional[bytes] = None
        self._last_send = 0.0
        self._rx_buffer = bytearray()

    def __enter__(self) -> "SerialFaceLink":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        if self._serial.is_open:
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
        # Switch to non-blocking reads now that the link is alive.
        self._serial.timeout = 0.0

    def _wait_for_ack(self, timeout: float = 2.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            ack = self._serial.read()
            if ack == b"A":
                return
        raise TimeoutError("Timed out waiting for acknowledgement from ESP32.")

    def send(self, command: FaceCommand, min_interval: float, *, force: bool = False) -> None:
        now = time.monotonic()
        if not force and now - self._last_send < min_interval:
            return
        payload = command.as_serial_payload()
        if not force and payload == self._last_payload:
            return
        self._serial.write(payload)
        self._last_send = now
        self._last_payload = payload

    def drain(self) -> None:
        available = self._serial.in_waiting
        if not available:
            return
        data = self._serial.read(available)
        if not data:
            return
        self._rx_buffer.extend(data)
        while True:
            newline = self._rx_buffer.find(b"\n")
            if newline == -1:
                break
            line = self._rx_buffer[:newline]
            del self._rx_buffer[: newline + 1]
            text = line.decode("utf-8", errors="ignore").strip()
            if text:
                print(f"[ESP32] {text}")


def compute_pan_tilt(
    frame_width: int,
    frame_height: int,
    face_rect: Tuple[int, int, int, int],
    deadzone: float,
) -> Tuple[float, float]:
    x, y, w, h = face_rect
    face_center_x = x + w / 2.0
    face_center_y = y + h / 2.0
    dx = (face_center_x - frame_width / 2.0) / (frame_width / 2.0)
    dy = (face_center_y - frame_height / 2.0) / (frame_height / 2.0)

    def apply_deadzone(value: float) -> float:
        if abs(value) <= deadzone:
            return 0.0
        sign = math.copysign(1.0, value)
        adjusted = (abs(value) - deadzone) / (1.0 - deadzone)
        return max(0.0, min(1.0, adjusted)) * sign

    pan = apply_deadzone(dx)
    tilt = apply_deadzone(dy)
    return (
        max(-1.0, min(1.0, pan)),
        max(-1.0, min(1.0, tilt)),
    )


def detect_faces(detector: cv2.CascadeClassifier, gray_frame) -> Sequence[Tuple[int, int, int, int]]:
    return detector.detectMultiScale(
        gray_frame,
        scaleFactor=1.1,
        minNeighbors=5,
        minSize=(30, 30),
        flags=cv2.CASCADE_SCALE_IMAGE,
    )


def select_primary_face(faces: Sequence[Tuple[int, int, int, int]]) -> Optional[Tuple[int, int, int, int]]:
    if len(faces) == 0:
        return None
    return max(faces, key=lambda rect: rect[2] * rect[3])


def annotate_frame(frame, faces: Sequence[Tuple[int, int, int, int]], command: FaceCommand) -> None:
    for (x, y, w, h) in faces:
        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(frame, "Face", (x, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    status = "TRACK" if command.face_detected else "NOFACE"
    cv2.putText(
        frame,
        f"{status} pan={command.pan:+.2f} tilt={command.tilt:+.2f}",
        (10, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 0) if command.face_detected else (0, 0, 255),
        2,
    )


def configure_camera(index: int, width: int, height: int) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open camera index {index}.")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    return cap


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Send TRACK commands using a webcam feed.")
    parser.add_argument("--serial-port", help="Serial device for the ESP32 (auto-detect).")
    parser.add_argument("--baudrate", type=int, default=115200, help="Serial baudrate (default: 115200).")
    parser.add_argument("--timeout", type=float, default=0.5, help="Serial read timeout in seconds.")
    parser.add_argument("--deadzone", type=float, default=0.05, help="Normalized deadzone radius.")
    parser.add_argument("--send-interval", type=float, default=0.05, help="Seconds between serial updates.")
    parser.add_argument("--camera-index", type=int, default=0, help="OpenCV camera index (default: 0).")
    parser.add_argument("--frame-width", type=int, default=640, help="Camera frame width.")
    parser.add_argument("--frame-height", type=int, default=480, help="Camera frame height.")
    parser.add_argument("--cascade", default=DEFAULT_CASCADE, help="Path to Haar cascade classifier.")
    parser.add_argument("--no-display", action="store_true", help="Disable the debug OpenCV window.")
    parser.add_argument(
        "--skip-handshake",
        action="store_true",
        help="Skip the 1/0 handshake if the firmware does not expect it.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    display = not args.no_display

    try:
        port = auto_detect_port(args.serial_port)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 2

    cascade = cv2.CascadeClassifier(args.cascade)
    if cascade.empty():
        print(f"Failed to load Haar cascade from {args.cascade}", file=sys.stderr)
        return 2

    try:
        cap = configure_camera(args.camera_index, args.frame_width, args.frame_height)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 2

    print(f"Streaming TRACK commands on {port} @ {args.baudrate} baud. Press Ctrl+C to stop.")

    try:
        with SerialFaceLink(port=port, baudrate=args.baudrate, timeout=args.timeout) as link:
            if not args.skip_handshake:
                try:
                    link.reset_line()
                    link.verify_link()
                    print("Serial handshake completed.")
                except TimeoutError as exc:
                    print(f"Handshake failed: {exc}", file=sys.stderr)
                    return 3

            while True:
                ok, frame = cap.read()
                if not ok:
                    print("Camera frame read failed, exiting.", file=sys.stderr)
                    break

                frame_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                faces = detect_faces(cascade, frame_gray)
                face_rect = select_primary_face(faces)

                if face_rect is not None:
                    pan, tilt = compute_pan_tilt(
                        frame.shape[1], frame.shape[0], face_rect, args.deadzone
                    )
                    command = FaceCommand(pan=pan, tilt=tilt, face_detected=True)
                else:
                    command = FaceCommand(pan=0.0, tilt=0.0, face_detected=False)

                link.send(command, min_interval=args.send_interval)
                link.drain()

                if display:
                    annotated = frame.copy()
                    annotate_frame(annotated, faces, command)
                    if face_rect is not None:
                        cx = int(face_rect[0] + face_rect[2] / 2)
                        cy = int(face_rect[1] + face_rect[3] / 2)
                        cv2.circle(annotated, (cx, cy), 4, (0, 255, 0), -1)
                    cv2.imshow("Serial Face Tracker", annotated)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        print("Quit signal received (q).")
                        break
    except KeyboardInterrupt:
        print("Interrupted by user.")
    finally:
        cap.release()
        cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    sys.exit(main())
