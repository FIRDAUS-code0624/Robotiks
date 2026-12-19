"""Modul AI Surveillance: visualisasi real-time, status kontrol, dan event history."""

from collections import deque
import csv
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from config import (
    EVENT_LOG_COOLDOWN_SEC,
    EVENT_LOG_PATH,
    MAX_HUD_EVENTS,
)
from detector import Detection
from robot_control import ControlDecision, RobotCommand

# Warna BGR OpenCV per kelas objek
CLASS_COLORS_BGR: dict[str, tuple[int, int, int]] = {
    "cellphone": (60, 200, 60),   # Hijau
    "scissors": (235, 165, 50),   # Biru-cyan
    "mouse": (40, 175, 255),      # Oranye
}

COMMAND_COLORS_BGR: dict[RobotCommand, tuple[int, int, int]] = {
    RobotCommand.FORWARD: (40, 180, 40),
    RobotCommand.LEFT: (210, 140, 30),
    RobotCommand.RIGHT: (30, 145, 235),
    RobotCommand.BACKWARD: (180, 90, 200),
    RobotCommand.STOP: (40, 40, 210),
}


@dataclass(frozen=True)
class SurveillanceEvent:
    """Satu catatan riwayat deteksi & perintah robot."""

    timestamp: str
    command: str
    status_text: str
    object_count: int
    classes: str
    confidences: str

    def format_hud_line(self) -> str:
        time_only = self.timestamp.split(" ")[-1]
        if self.object_count == 0:
            return f"[{time_only}] {self.status_text}"
        return (
            f"[{time_only}] {self.status_text} "
            f"(n={self.object_count}, conf={self.confidences})"
        )


class SurveillanceMonitor:
    """Menggabungkan tampilan monitoring visual dan pencatatan riwayat deteksi."""

    def __init__(
        self,
        log_path: Path = EVENT_LOG_PATH,
        cooldown_sec: float = EVENT_LOG_COOLDOWN_SEC,
        max_hud_events: int = MAX_HUD_EVENTS,
    ) -> None:
        self.log_path = Path(log_path)
        self.cooldown_sec = cooldown_sec
        self.recent_events: deque[SurveillanceEvent] = deque(maxlen=max_hud_events)
        self._last_signature: tuple[str, tuple[str, ...], int] | None = None
        self._last_log_time: float = 0.0
        self._ensure_log_header()

    def _ensure_log_header(self) -> None:
        """Menyiapkan file CSV log riwayat deteksi jika belum ada."""
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        if not self.log_path.exists() or self.log_path.stat().st_size == 0:
            with self.log_path.open("w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(
                    [
                        "timestamp",
                        "command",
                        "status_text",
                        "object_count",
                        "classes",
                        "confidences",
                    ]
                )

    def record_event(
        self,
        detections: list[Detection],
        decision: ControlDecision,
        now: float,
    ) -> None:
        """Mencatat event deteksi ke memori & CSV tanpa duplikasi berlebihan."""
        sorted_labels = tuple(sorted(d.internal_label for d in detections))
        signature = (decision.status_text, sorted_labels, decision.object_count)

        state_changed = signature != self._last_signature
        cooldown_elapsed = (now - self._last_log_time) >= self.cooldown_sec

        # Catat langsung saat status/objek berubah.
        # Saat kondisi stabil dengan objek terdeteksi, catat ulang hanya setelah cooldown.
        # Saat 0 objek stabil, jangan spam baris NO OBJECT berulang kali.
        should_log = state_changed or (
            cooldown_elapsed and decision.object_count > 0
        )
        if not should_log:
            return

        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        classes_str = "|".join(d.internal_label for d in detections) or "-"
        conf_str = "|".join(f"{d.confidence:.2f}" for d in detections) or "-"

        event = SurveillanceEvent(
            timestamp=timestamp,
            command=decision.command.value,
            status_text=decision.status_text,
            object_count=decision.object_count,
            classes=classes_str,
            confidences=conf_str,
        )
        self.recent_events.appendleft(event)

        with self.log_path.open("a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    event.timestamp,
                    event.command,
                    event.status_text,
                    event.object_count,
                    event.classes,
                    event.confidences,
                ]
            )

        self._last_signature = signature
        self._last_log_time = now

    def render(
        self,
        frame: np.ndarray,
        detections: list[Detection],
        decision: ControlDecision,
        fps: float,
        serial_status: str,
        serial_ack: str = "",
        mode_label: str = "AI CONTROL",
    ) -> np.ndarray:
        """Menggambar bounding box, status kontrol aktual, dan event history ke frame."""
        canvas = frame.copy()
        height, width = canvas.shape[:2]

        # 1. Gambar semua bounding box & label hasil inference YOLOE
        for det in detections:
            x1, y1, x2, y2 = det.bbox_xyxy
            color = CLASS_COLORS_BGR.get(det.internal_label, (255, 255, 255))
            cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)

            label_text = f"{det.internal_label} {det.confidence:.2f}"
            (tw, th), baseline = cv2.getTextSize(
                label_text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2
            )
            pill_y1 = max(0, y1 - th - baseline - 8)
            cv2.rectangle(
                canvas,
                (x1, pill_y1),
                (x1 + tw + 10, pill_y1 + th + baseline + 8),
                color,
                -1,
            )
            cv2.putText(
                canvas,
                label_text,
                (x1 + 5, pill_y1 + th + 4),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (15, 15, 15),
                2,
                cv2.LINE_AA,
            )

        # 2. Panel header status kontrol aktual (menggambarkan perintah yang dikirim ke ESP32)
        banner_color = COMMAND_COLORS_BGR.get(decision.command, (50, 50, 50))
        overlay = canvas.copy()
        cv2.rectangle(overlay, (0, 0), (width, 96), (20, 20, 20), -1)
        cv2.addWeighted(overlay, 0.72, canvas, 0.28, 0, canvas)

        cv2.rectangle(canvas, (12, 12), (450, 84), banner_color, -1)
        cv2.putText(
            canvas,
            decision.status_text,
            (24, 52),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.9,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            f"CMD: {decision.command.value} | Mode: {mode_label}",
            (24, 76),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (240, 240, 240),
            1,
            cv2.LINE_AA,
        )

        # Informasi Surveillance & Serial di kanan atas
        info_x = 470
        detected_summary = ", ".join(decision.detected_labels) if decision.detected_labels else "None"
        cv2.putText(
            canvas,
            f"Objects Detected: {decision.object_count} [{detected_summary}]",
            (info_x, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            f"{serial_status} | FPS: {fps:.1f}",
            (info_x, 58),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.54,
            (200, 230, 255),
            1,
            cv2.LINE_AA,
        )
        if serial_ack:
            cv2.putText(
                canvas,
                f"ESP32: {serial_ack}",
                (info_x, 82),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (170, 255, 170),
                1,
                cv2.LINE_AA,
            )

        # 3. Panel Event History di kiri bawah
        events = list(self.recent_events)
        panel_height = 34 + max(1, len(events)) * 22
        panel_y1 = max(105, height - panel_height - 12)
        hist_overlay = canvas.copy()
        cv2.rectangle(
            hist_overlay,
            (12, panel_y1),
            (min(width - 12, 620), height - 12),
            (18, 18, 18),
            -1,
        )
        cv2.addWeighted(hist_overlay, 0.72, canvas, 0.28, 0, canvas)

        cv2.putText(
            canvas,
            "SURVEILLANCE EVENT HISTORY",
            (22, panel_y1 + 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (120, 220, 255),
            1,
            cv2.LINE_AA,
        )
        if not events:
            cv2.putText(
                canvas,
                "Menunggu event deteksi...",
                (22, panel_y1 + 46),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (200, 200, 200),
                1,
                cv2.LINE_AA,
            )
        else:
            for idx, ev in enumerate(events):
                cv2.putText(
                    canvas,
                    ev.format_hud_line(),
                    (22, panel_y1 + 46 + idx * 22),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.46,
                    (230, 230, 230),
                    1,
                    cv2.LINE_AA,
                )

        # 4. Panduan tombol singkat di kanan bawah
        hint_text = "[Q/ESC] Quit  [SPACE] E-STOP  [M] Manual Mode"
        (hw, _), _ = cv2.getTextSize(hint_text, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1)
        cv2.putText(
            canvas,
            hint_text,
            (max(12, width - hw - 16), height - 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (220, 220, 220),
            1,
            cv2.LINE_AA,
        )

        return canvas
