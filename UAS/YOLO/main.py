"""Entry point aplikasi terintegrasi AI Surveillance & AI Control (YOLOE + OBS + ESP32)."""

import argparse
import sys
import time

import cv2

from camera import OBSVirtualCamera, OBSVirtualCameraError
from config import (
    CAMERA_BACKEND,
    CONFIDENCE_THRESHOLD,
    DEVICE,
    IOU_THRESHOLD,
    MODEL_PATH,
    OBS_CAMERA_INDEX,
    SAFE_TRANSITION_DELAY_SEC,
    SERIAL_BAUDRATE,
    SERIAL_PORT,
    WINDOW_NAME,
)
from detector import YOLOEDetector
from esp32_serial import ESP32SerialClient
from robot_control import ControlDecision, RobotCommand, RobotController
from surveillance import SurveillanceMonitor

_MANUAL_KEY_MAP: dict[int, tuple[RobotCommand, str]] = {
    ord("w"): (RobotCommand.FORWARD, "MANUAL: FORWARD"),
    ord("s"): (RobotCommand.BACKWARD, "MANUAL: BACKWARD"),
    ord("a"): (RobotCommand.LEFT, "MANUAL: LEFT"),
    ord("d"): (RobotCommand.RIGHT, "MANUAL: RIGHT"),
    ord("x"): (RobotCommand.STOP, "MANUAL: STOP"),
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="UAS Robotika: YOLOE Open-Vocabulary Surveillance & ESP32 Robot Control"
    )
    parser.add_argument(
        "--camera-index",
        type=int,
        default=OBS_CAMERA_INDEX,
        help=f"Indeks device OBS Virtual Camera (default: {OBS_CAMERA_INDEX})",
    )
    parser.add_argument(
        "--camera-backend",
        choices=["dshow", "msmf", "any"],
        default=CAMERA_BACKEND,
        help=f"Backend OpenCV untuk OBS Virtual Camera (default: {CAMERA_BACKEND})",
    )
    parser.add_argument(
        "--port",
        type=str,
        default=SERIAL_PORT,
        help=f"COM port ESP32 (default: {SERIAL_PORT})",
    )
    parser.add_argument(
        "--baudrate",
        type=int,
        default=SERIAL_BAUDRATE,
        help=f"Baud rate serial ESP32 (default: {SERIAL_BAUDRATE})",
    )
    parser.add_argument(
        "--no-serial",
        action="store_true",
        help="Jalankan tanpa koneksi serial ESP32 (monitoring saja)",
    )
    parser.add_argument(
        "--model",
        type=str,
        default=MODEL_PATH,
        help=f"Path/nama checkpoint YOLOE pretrained (default: {MODEL_PATH})",
    )
    parser.add_argument(
        "--conf",
        type=float,
        default=CONFIDENCE_THRESHOLD,
        help=f"Confidence threshold deteksi (default: {CONFIDENCE_THRESHOLD})",
    )
    parser.add_argument(
        "--iou",
        type=float,
        default=IOU_THRESHOLD,
        help=f"IoU threshold NMS (default: {IOU_THRESHOLD})",
    )
    parser.add_argument(
        "--device",
        type=str,
        default=DEVICE,
        help="Device inference ('cuda', 'cpu', atau kosongkan untuk otomatis)",
    )
    return parser.parse_args()


def _dispatch_command(
    command: RobotCommand,
    controller: RobotController,
    esp32: ESP32SerialClient,
    now: float,
) -> None:
    """Mengirim perintah ke ESP32 sesuai aturan transisi aman dan heartbeat."""
    sequence = controller.build_dispatch_sequence(command, now)
    for idx, cmd in enumerate(sequence):
        esp32.send_command(cmd)
        controller.mark_sent(cmd, time.monotonic())
        if idx < len(sequence) - 1 and cmd == RobotCommand.STOP:
            time.sleep(SAFE_TRANSITION_DELAY_SEC)


def main() -> int:
    args = parse_args()

    camera = OBSVirtualCamera(
        camera_index=args.camera_index,
        backend=args.camera_backend,
    )
    esp32 = ESP32SerialClient(
        port=args.port,
        baudrate=args.baudrate,
        enabled=not args.no_serial,
    )
    controller = RobotController()
    surveillance = SurveillanceMonitor()

    print(f"[INFO] Memuat model YOLOE: {args.model} ...")
    detector = YOLOEDetector(
        model_path=args.model,
        conf=args.conf,
        iou=args.iou,
        device=args.device,
    )
    print(f"[INFO] Kelas aktif YOLOE: {detector.prompts} -> {list(detector.prompt_to_label.values())}")

    try:
        print(f"[INFO] Membuka OBS Virtual Camera pada indeks {args.camera_index} ({args.camera_backend}) ...")
        camera.open()
    except OBSVirtualCameraError as exc:
        print(f"\n[ERROR KAMERA]\n{exc}", file=sys.stderr)
        return 1

    if args.no_serial:
        print("[INFO] Mode --no-serial aktif (tidak mengirim perintah ke COM port).")
    elif esp32.connect():
        print(f"[INFO] Terhubung ke ESP32 di {args.port} @ {args.baudrate} bps.")
    else:
        print(f"[WARNING] {esp32.last_error}. Surveillance tetap berjalan dengan status DISCONNECTED.")

    emergency_stop = False
    manual_mode = False
    manual_command = RobotCommand.STOP
    manual_status = "MANUAL: STOP"

    prev_frame_time = time.monotonic()
    fps = 0.0

    try:
        while True:
            try:
                frame = camera.read()
            except OBSVirtualCameraError as exc:
                # Kamera gagal/terputus -> paksa STOP segera sebelum keluar
                esp32.send_command(RobotCommand.STOP)
                print(f"\n[ERROR KAMERA]\n{exc}", file=sys.stderr)
                return 1

            if frame is None:
                # Drop frame sementara: kirim STOP demi keamanan dan tunggu frame berikutnya
                _dispatch_command(RobotCommand.STOP, controller, esp32, time.monotonic())
                continue

            now = time.monotonic()
            dt = now - prev_frame_time
            if dt > 0:
                fps = 0.85 * fps + 0.15 * (1.0 / dt) if fps > 0 else (1.0 / dt)
            prev_frame_time = now

            # Satu kali inference YOLOE untuk Surveillance dan Control sekaligus
            detections = detector.detect(frame)
            ai_decision = controller.decide(detections)

            if emergency_stop:
                active_decision = ControlDecision(
                    command=RobotCommand.STOP,
                    status_text="STOP: EMERGENCY STOP",
                    reason="Emergency stop aktif (SPACE)",
                    object_count=ai_decision.object_count,
                    detected_labels=ai_decision.detected_labels,
                )
                mode_label = "E-STOP"
            elif manual_mode:
                active_decision = ControlDecision(
                    command=manual_command,
                    status_text=manual_status,
                    reason="Kontrol manual aktif (W/A/S/D/X)",
                    object_count=ai_decision.object_count,
                    detected_labels=ai_decision.detected_labels,
                )
                mode_label = "MANUAL (W/A/S/D/X)"
            else:
                active_decision = ai_decision
                mode_label = "AI CONTROL"

            _dispatch_command(active_decision.command, controller, esp32, now)
            surveillance.record_event(detections, active_decision, now)

            display_frame = surveillance.render(
                frame=frame,
                detections=detections,
                decision=active_decision,
                fps=fps,
                serial_status=esp32.status_label(),
                serial_ack=esp32.last_ack,
                mode_label=mode_label,
            )
            cv2.imshow(WINDOW_NAME, display_frame)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):  # 'q' atau ESC
                break
            elif key == ord(" "):  # Toggle Emergency STOP
                emergency_stop = not emergency_stop
                if emergency_stop:
                    manual_command = RobotCommand.STOP
                    manual_status = "MANUAL: STOP"
                    esp32.send_command(RobotCommand.STOP)
                    controller.mark_sent(RobotCommand.STOP, time.monotonic())
            elif key == ord("m"):  # Toggle Manual Mode (termasuk fungsi BACKWARD manual)
                manual_mode = not manual_mode
                manual_command = RobotCommand.STOP
                manual_status = "MANUAL: STOP"
                esp32.send_command(RobotCommand.STOP)
                controller.mark_sent(RobotCommand.STOP, time.monotonic())
            elif manual_mode and not emergency_stop and key in _MANUAL_KEY_MAP:
                manual_command, manual_status = _MANUAL_KEY_MAP[key]

    except KeyboardInterrupt:
        print("\n[INFO] Dihentikan oleh pengguna (Ctrl+C).")
    finally:
        # Fail-safe wajib: pastikan motor berhenti saat program berakhir
        esp32.close()
        camera.release()
        cv2.destroyAllWindows()
        print("[INFO] Robot STOP dikirim, kamera & port serial ditutup.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
