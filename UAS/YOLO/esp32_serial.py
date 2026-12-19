"""Modul komunikasi serial PySerial dari Python ke ESP32."""

import time
import serial

from config import (
    SERIAL_BAUDRATE,
    SERIAL_CONNECT_WAIT_SEC,
    SERIAL_ENABLED,
    SERIAL_PORT,
    SERIAL_TIMEOUT_SEC,
)
from robot_control import RobotCommand


class ESP32SerialClient:
    """Mengirim perintah kendali robot ke ESP32 melalui port serial."""

    def __init__(
        self,
        port: str = SERIAL_PORT,
        baudrate: int = SERIAL_BAUDRATE,
        timeout: float = SERIAL_TIMEOUT_SEC,
        connect_wait_sec: float = SERIAL_CONNECT_WAIT_SEC,
        enabled: bool = SERIAL_ENABLED,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.connect_wait_sec = connect_wait_sec
        self.enabled = enabled
        self._serial: serial.Serial | None = None
        self.last_error: str | None = None
        self.last_ack: str = ""

    @property
    def is_connected(self) -> bool:
        return bool(self._serial is not None and self._serial.is_open)

    def connect(self) -> bool:
        """Membuka koneksi serial ke ESP32 dan langsung mengirim STOP awal."""
        if not self.enabled:
            self.last_error = "Mode tanpa serial (--no-serial)"
            return False

        try:
            ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout,
                write_timeout=self.timeout,
            )
            # ESP32 sering melakukan auto-reset saat port serial dibuka
            time.sleep(self.connect_wait_sec)
            ser.reset_input_buffer()
            ser.reset_output_buffer()
            self._serial = ser
            self.last_error = None
            self.send_command(RobotCommand.STOP)
            return True
        except serial.SerialException as exc:
            self._serial = None
            self.last_error = f"Gagal membuka {self.port}: {exc}"
            return False

    def send_command(self, command: RobotCommand) -> bool:
        """Mengirim satu perintah ASCII berakhiran newline ke ESP32."""
        if not self.enabled:
            return False

        if not self.is_connected or self._serial is None:
            return False

        payload = f"{command.value}\n".encode("ascii")
        try:
            self._serial.write(payload)
            self._serial.flush()
            self._drain_responses()
            self.last_error = None
            return True
        except serial.SerialException as exc:
            self.last_error = f"Error tulis serial ({self.port}): {exc}"
            return False

    def _drain_responses(self) -> None:
        """Membaca respon ACK/WARN non-blocking dari buffer ESP32 jika tersedia."""
        if self._serial is None or not self._serial.is_open:
            return
        while self._serial.in_waiting > 0:
            line = self._serial.readline().decode("utf-8", errors="replace").strip()
            if line:
                self.last_ack = line

    def status_label(self) -> str:
        """Ringkasan status koneksi serial untuk ditampilkan di HUD."""
        if not self.enabled:
            return "SERIAL: OFF (--no-serial)"
        if self.is_connected:
            return f"SERIAL: {self.port} @ {self.baudrate}"
        return f"SERIAL: DISCONNECTED ({self.port})"

    def close(self) -> None:
        """Memastikan motor dihentikan sebelum port serial ditutup."""
        if self._serial is not None:
            try:
                if self._serial.is_open:
                    self.send_command(RobotCommand.STOP)
                    time.sleep(0.05)
                    self._serial.close()
            except serial.SerialException:
                pass
            finally:
                self._serial = None
