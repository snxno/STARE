#!/usr/bin/env python3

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

PREFERRED_PORTS = ("/dev/ttyAMA10", "/dev/ttyAMA0")


def list_serial_ports() -> Tuple[str, ...]:
    """Return serial ports that look like USB UART devices."""
    ports = []
    for port in serial.tools.list_ports.comports():
        if "USB" in port.device or "ACM" in port.device or "ttyAMA" in port.device:
            ports.append(port.device)
    return tuple(sorted(ports))


def auto_detect_port(explicit_port: Optional[str]) -> str:
    """Pick a serial port based on user input or detection."""
    if explicit_port:
        return explicit_port

    candidates = list_serial_ports()
    for preferred in PREFERRED_PORTS:
        if preferred in candidates:
            return preferred
    if not candidates:
        raise RuntimeError("No USB serial ports detected. Pass --serial-port explicitly.")
    if len(candidates) > 1:
        raise RuntimeError(
            "Multiple USB serial devices found. "
            f"Pick one with --serial-port. Candidates: {', '.join(candidates)}"
        )
    return candidates[0]


@dataclass
class FaceCommand:
    pan: float
    tilt: float
    face_detected: bool

    def as_serial_payload(self) -> bytes:
        tag = "TRACK" if self.face_detected else "NOFACE"
        if self.face_detected:
            payload = f"{tag},{self.pan:.3f},{self.tilt:.3f}\n"
        else:
            payload = f"{tag}\n"
        return payload.encode("ascii")


class SerialFaceLink:
    """Thin wrapper that handles serial writes and connection startup."""

    def __init__(self, port: str, baudrate: int, timeout: float) -> None:
        try:
            self._serial = serial.Serial(port=port, baudrate=baudrate, timeout=timeout)
        except serial.SerialException as exc:
            raise RuntimeError(f"Failed to open serial port {port}: {exc}") from exc

        # Allow ESP32 time to reset after the port opens.
        time.sleep(2.0)
        self._last_send = 0.0
        self._last_payload: Optional[bytes] = None

    def __enter__(self) -> "SerialFaceLink":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def send(self, command: FaceCommand, min_interval: float) -> None:
        now = time.monotonic()
        if now - self._last_send < min_interval:
            return
        payload = command.as_serial_payload()
        if payload == self._last_payload:
            return
        self._serial.write(payload)
        self._last_send = now
        self._last_payload = payload

    def close(self) -> None:
        self._serial.close()


def compute_pan_tilt(
    frame_width: int,
    frame_height: int,
    face_rect: Tuple[int, int, int, int],
    deadzone: float,
) -> Tuple[float, float]:
    """Return normalized pan/tilt offsets in range [-1, 1]."""
    x, y, w, h = face_rect
    face_center_x = x + w / 2.0
    face_center_y = y + h / 2.0
    dx = (face_center_x - frame_width / 2.0) / (frame_width / 2.0)
    dy = (face_center_y - frame_height / 2.0) / (frame_height / 2.0)

    # Apply deadzone around the center.
    def apply_deadzone(value: float) -> float:
        if abs(value) <= deadzone:
            return 0.0
        # Re-scale so that after the deadzone the output ramps smoothly.
        sign = math.copysign(1.0, value)
        adjusted = (abs(value) - deadzone) / (1.0 - deadzone)
        return max(0.0, min(1.0, adjusted)) * sign

    pan = apply_deadzone(dx)
    tilt = apply_deadzone(dy)
    return (
        max(-1.0, min(1.0, pan)),
        max(-1.0, min(1.0, tilt)),
    )


def configure_camera(width: int, height: int) -> Picamera2:
    """Create and start a Picamera2 instance with GOAT.py defaults."""
    picam2 = Picamera2()
    config = picam2.create_preview_configuration(main={"size": (width, height), "format": "RGB888"})
    picam2.configure(config)
    picam2.start()
    return picam2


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


def annotate_frame(frame_bgr, faces: Sequence[Tuple[int, int, int, int]]) -> None:
    """Draw rectangles and labels for each detected face plus face count."""
    for (x, y, w, h) in faces:
        cv2.rectangle(frame_bgr, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(frame_bgr, "Face", (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

    cv2.putText(
        frame_bgr,
        f"Faces: {len(faces)}",
        (10, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        1,
        (0, 255, 0),
        2,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Track a face with OpenCV and stream pan/tilt commands to an ESP32."
    )
    parser.add_argument("--serial-port", help="USB serial device for the ESP32 (auto-detect by default).")
    parser.add_argument("--baudrate", type=int, default=115200, help="Serial baudrate (default: 115200).")
    parser.add_argument(
        "--no-display",
        action="store_true",
        help="Disable the debug window (enabled by default).",
    )
    parser.add_argument("--deadzone", type=float, default=0.05, help="Normalized deadzone around frame center.")
    parser.add_argument("--send-interval", type=float, default=0.05, help="Seconds between serial updates.")
    parser.add_argument(
        "--cascade",
        default="/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml",
        help="Path to Haar cascade classifier.",
    )
    parser.add_argument("--timeout", type=float, default=0.1, help="Serial read timeout (default: 0.1s).")
    parser.add_argument("--frame-width", type=int, default=640, help="Picamera2 frame width (default: 640).")
    parser.add_argument("--frame-height", type=int, default=480, help="Picamera2 frame height (default: 480).")
    args = parser.parse_args()
    display = not args.no_display

    port = auto_detect_port(args.serial_port)

    detector = cv2.CascadeClassifier(args.cascade)
    if detector.empty():
        raise RuntimeError(f"Failed to load Haar cascade from {args.cascade}")

    picam2 = configure_camera(width=args.frame_width, height=args.frame_height)

    print(f"Streaming commands on {port} @ {args.baudrate} baud. Press Ctrl+C to stop.", file=sys.stderr)

    try:
        with SerialFaceLink(port=port, baudrate=args.baudrate, timeout=args.timeout) as link:
            while True:
                frame_rgb = picam2.capture_array()
                frame_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
                frame_height, frame_width = frame_bgr.shape[:2]

                gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
                faces = detect_faces(detector, gray)
                face_rect = select_primary_face(faces)

                if face_rect is not None:
                    pan, tilt = compute_pan_tilt(frame_width, frame_height, face_rect, args.deadzone)
                    command = FaceCommand(pan=pan, tilt=tilt, face_detected=True)
                else:
                    command = FaceCommand(pan=0.0, tilt=0.0, face_detected=False)

                link.send(command, min_interval=args.send_interval)

                if display:
                    annotated = frame_bgr.copy()
                    annotate_frame(annotated, faces)
                    if face_rect is not None:
                        cx = int(face_rect[0] + face_rect[2] / 2)
                        cy = int(face_rect[1] + face_rect[3] / 2)
                        cv2.circle(annotated, (cx, cy), 4, (0, 255, 0), -1)
                        cv2.putText(
                            annotated,
                            f"pan={command.pan:+.2f} tilt={command.tilt:+.2f}",
                            (10, 70),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.7,
                            (0, 255, 0),
                            2,
                        )
                    else:
                        cv2.putText(
                            annotated,
                            "No face detected",
                            (10, 70),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.7,
                            (0, 0, 255),
                            2,
                        )
                    cv2.imshow("Face Tracker", annotated)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        print("Quit signal received (q).", file=sys.stderr)
                        break
    except KeyboardInterrupt:
        print("Interrupted by user.", file=sys.stderr)
    finally:
        picam2.stop()
        picam2.close()
        if display:
            cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    sys.exit(main())
