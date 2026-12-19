"""Modul logika kendali robot berbasis kelas objek (AI for Control)."""

from dataclasses import dataclass
from enum import Enum

from config import (
    HEARTBEAT_INTERVAL_SEC,
    SAFE_TRANSITION_STOP,
)
from detector import Detection


class RobotCommand(str, Enum):
    """Perintah gerakan diskrit yang dikirim ke ESP32."""

    STOP = "STOP"
    FORWARD = "FORWARD"
    LEFT = "LEFT"
    RIGHT = "RIGHT"
    BACKWARD = "BACKWARD"  # Tersedia untuk kendali manual/tambahan


# Pemetaan TETAP AI Control (1 objek -> 1 perintah gerakan)
SINGLE_OBJECT_COMMAND_MAP: dict[str, tuple[RobotCommand, str]] = {
    "cellphone": (RobotCommand.FORWARD, "FORWARD: CELLPHONE"),
    "scissors": (RobotCommand.LEFT, "LEFT: SCISSORS"),
    "mouse": (RobotCommand.RIGHT, "RIGHT: MOUSE"),
}


@dataclass(frozen=True)
class ControlDecision:
    """Hasil keputusan kendali robot untuk satu frame."""

    command: RobotCommand
    status_text: str
    reason: str
    object_count: int
    detected_labels: tuple[str, ...]


class RobotController:
    """Menerjemahkan hasil deteksi YOLOE menjadi perintah motor ESP32.

    Aturan mutlak:
    - 0 objek        -> STOP
    - Tepat 1 objek  -> cellphone=FORWARD, scissors=LEFT, mouse=RIGHT
    - 2+ objek       -> STOP (tanpa prioritas kelas atau confidence tertinggi)
    """

    def __init__(
        self,
        heartbeat_interval_sec: float = HEARTBEAT_INTERVAL_SEC,
        safe_transition_stop: bool = SAFE_TRANSITION_STOP,
    ) -> None:
        self.heartbeat_interval_sec = heartbeat_interval_sec
        self.safe_transition_stop = safe_transition_stop
        self.last_command: RobotCommand | None = None
        self.last_sent_time: float = 0.0

    def decide(self, detections: list[Detection]) -> ControlDecision:
        """Menghitung keputusan kendali hanya dari jumlah dan kelas objek valid."""
        count = len(detections)
        labels = tuple(det.internal_label for det in detections)

        if count == 0:
            return ControlDecision(
                command=RobotCommand.STOP,
                status_text="STOP: NO OBJECT",
                reason="Tidak ada objek terdeteksi",
                object_count=0,
                detected_labels=labels,
            )

        if count >= 2:
            return ControlDecision(
                command=RobotCommand.STOP,
                status_text="STOP: MULTIPLE OBJECTS",
                reason=f"Terdeteksi {count} objek ({', '.join(labels)})",
                object_count=count,
                detected_labels=labels,
            )

        # Tepat 1 objek
        only_label = labels[0]
        mapped = SINGLE_OBJECT_COMMAND_MAP.get(only_label)
        if mapped is None:
            return ControlDecision(
                command=RobotCommand.STOP,
                status_text="STOP: UNKNOWN OBJECT",
                reason=f"Label tidak dikenal: {only_label}",
                object_count=count,
                detected_labels=labels,
            )

        command, status_text = mapped
        return ControlDecision(
            command=command,
            status_text=status_text,
            reason=f"Tepat 1 objek terdeteksi: {only_label}",
            object_count=1,
            detected_labels=labels,
        )

    def build_dispatch_sequence(
        self, command: RobotCommand, now: float
    ) -> list[RobotCommand]:
        """Menentukan urutan perintah serial yang perlu dikirim pada timestamp `now`.

        - Mengirim segera saat perintah berubah (dengan STOP singkat saat transisi
          antar-arah gerak jika `safe_transition_stop=True`).
        - Mengirim ulang perintah aktif setiap `heartbeat_interval_sec` agar
          watchdog di firmware ESP32 tidak memutus motor saat objek ditahan stabil.
        """
        if self.last_command is None or command != self.last_command:
            sequence: list[RobotCommand] = []
            if (
                self.safe_transition_stop
                and self.last_command is not None
                and self.last_command != RobotCommand.STOP
                and command != RobotCommand.STOP
            ):
                sequence.append(RobotCommand.STOP)
            sequence.append(command)
            return sequence

        if (now - self.last_sent_time) >= self.heartbeat_interval_sec:
            return [command]

        return []

    def mark_sent(self, command: RobotCommand, now: float) -> None:
        """Mencatat perintah terakhir yang berhasil dikirim."""
        self.last_command = command
        self.last_sent_time = now
