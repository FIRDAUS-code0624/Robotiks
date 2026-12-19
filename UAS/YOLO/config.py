"""Konfigurasi terpusat sistem YOLOE Surveillance & Object-Based Robot Control."""

from pathlib import Path

# ---------------------------------------------------------------------------
# Konfigurasi Model AI (Ultralytics YOLOE Open-Vocabulary)
# ---------------------------------------------------------------------------
MODEL_PATH: str = "yoloe-26n-seg.pt"

# Pemetaan WAJIB: text prompt untuk YOLOE -> label internal sistem.
# Urutan kunci menentukan urutan kelas yang dikirim ke model.set_classes().
PROMPT_TO_INTERNAL_LABEL: dict[str, str] = {
    "cell phone": "cellphone",
    "scissors": "scissors",
    "computer mouse": "mouse",
}

CONFIDENCE_THRESHOLD: float = 0.35
IOU_THRESHOLD: float = 0.45
IMGSZ: int = 640
DEVICE: str | None = None  # None = otomatis (CUDA jika tersedia, selain itu CPU)

# ---------------------------------------------------------------------------
# Konfigurasi Kamera (OBS Virtual Camera sebagai sumber utama, TANPA fallback)
# ---------------------------------------------------------------------------
# Sesuaikan indeks device OBS Virtual Camera pada laptop Anda (seringnya 1 atau 2).
# Indeks 0 biasanya kamera internal laptop dan TIDAK dijadikan fallback otomatis.
OBS_CAMERA_INDEX: int = 1
CAMERA_BACKEND: str = "dshow"  # Pilihan: "dshow", "msmf", "any"
CAMERA_WIDTH: int = 1280
CAMERA_HEIGHT: int = 720
CAMERA_FPS: int = 30
MAX_CONSECUTIVE_READ_FAILURES: int = 15

# ---------------------------------------------------------------------------
# Konfigurasi Komunikasi Serial ESP32
# ---------------------------------------------------------------------------
# Sesuaikan COM port dengan ESP32 di Device Manager (mis. "COM3", "COM5").
SERIAL_PORT: str = "COM3"
SERIAL_BAUDRATE: int = 115200
SERIAL_TIMEOUT_SEC: float = 0.1
SERIAL_CONNECT_WAIT_SEC: float = 2.0
SERIAL_ENABLED: bool = True

# Interval heartbeat agar watchdog di firmware ESP32 tidak memutus motor
# saat satu objek terdeteksi secara kontinu.
HEARTBEAT_INTERVAL_SEC: float = 0.20

# Jeda pengaman (kirim STOP singkat sebelum berpindah arah gerak langsung).
SAFE_TRANSITION_STOP: bool = True
SAFE_TRANSITION_DELAY_SEC: float = 0.03

# ---------------------------------------------------------------------------
# Konfigurasi Surveillance & Logging
# ---------------------------------------------------------------------------
WINDOW_NAME: str = "YOLOE Surveillance & ESP32 Robot Control (OBS Virtual Camera)"
EVENT_LOG_PATH: Path = Path("logs") / "surveillance_events.csv"
EVENT_LOG_COOLDOWN_SEC: float = 2.0
MAX_HUD_EVENTS: int = 5
