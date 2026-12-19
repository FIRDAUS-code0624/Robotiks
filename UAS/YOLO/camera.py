"""Modul pembaca video OBS Virtual Camera via OpenCV tanpa fallback kamera internal."""

import cv2
import numpy as np

from config import (
    CAMERA_BACKEND,
    CAMERA_FPS,
    CAMERA_HEIGHT,
    CAMERA_WIDTH,
    MAX_CONSECUTIVE_READ_FAILURES,
    OBS_CAMERA_INDEX,
)

_BACKEND_MAP: dict[str, int] = {
    "dshow": cv2.CAP_DSHOW,
    "msmf": cv2.CAP_MSMF,
    "any": cv2.CAP_ANY,
}


class OBSVirtualCameraError(RuntimeError):
    """Error khusus saat OBS Virtual Camera tidak aktif atau gagal dibaca."""


class OBSVirtualCamera:
    """Mengelola koneksi eksklusif ke OBS Virtual Camera.

    Kamera internal laptop TIDAK pernah digunakan sebagai fallback otomatis.
    """

    def __init__(
        self,
        camera_index: int = OBS_CAMERA_INDEX,
        backend: str = CAMERA_BACKEND,
        width: int = CAMERA_WIDTH,
        height: int = CAMERA_HEIGHT,
        fps: int = CAMERA_FPS,
        max_read_failures: int = MAX_CONSECUTIVE_READ_FAILURES,
    ) -> None:
        self.camera_index = camera_index
        self.backend_name = backend.lower()
        self.backend_flag = _BACKEND_MAP.get(self.backend_name, cv2.CAP_ANY)
        self.width = width
        self.height = height
        self.fps = fps
        self.max_read_failures = max_read_failures
        self._cap: cv2.VideoCapture | None = None
        self._consecutive_failures = 0

    def open(self) -> None:
        """Membuka OBS Virtual Camera pada indeks yang dikonfigurasi."""
        if self._cap is not None:
            self.release()

        cap = cv2.VideoCapture(self.camera_index, self.backend_flag)
        if not cap or not cap.isOpened():
            if cap:
                cap.release()
            raise OBSVirtualCameraError(
                f"OBS Virtual Camera pada indeks {self.camera_index} "
                f"(backend='{self.backend_name}') tidak dapat dibuka.\n"
                "Pastikan:\n"
                "1. Aplikasi OBS Studio sudah dibuka dan 'Start Virtual Camera' AKTIF.\n"
                "2. Indeks OBS_CAMERA_INDEX / --camera-index sesuai device OBS Virtual Camera.\n"
                "3. Fallback ke kamera internal laptop sengaja dinonaktifkan."
            )

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)

        ok, test_frame = cap.read()
        if not ok or test_frame is None or test_frame.size == 0:
            cap.release()
            raise OBSVirtualCameraError(
                f"OBS Virtual Camera pada indeks {self.camera_index} terbuka, "
                "tetapi belum mengirim frame video.\n"
                "Pastikan 'Start Virtual Camera' di OBS sudah aktif dan "
                "indeks perangkat benar."
            )

        self._cap = cap
        self._consecutive_failures = 0

    def read(self) -> np.ndarray | None:
        """Membaca satu frame terbaru dari OBS Virtual Camera.

        Mengembalikan None jika terjadi drop frame sementara; melempar
        OBSVirtualCameraError jika gagal membaca berturut-turut melebihi batas.
        """
        if self._cap is None or not self._cap.isOpened():
            raise OBSVirtualCameraError(
                "OBS Virtual Camera belum terbuka atau koneksi terputus."
            )

        ok, frame = self._cap.read()
        if not ok or frame is None or frame.size == 0:
            self._consecutive_failures += 1
            if self._consecutive_failures >= self.max_read_failures:
                raise OBSVirtualCameraError(
                    f"Gagal membaca frame dari OBS Virtual Camera (indeks {self.camera_index}) "
                    f"sebanyak {self._consecutive_failures} kali berturut-turut. "
                    "Periksa apakah OBS Virtual Camera masih aktif."
                )
            return None

        self._consecutive_failures = 0
        return frame

    def release(self) -> None:
        """Menutup handle OBS Virtual Camera."""
        if self._cap is not None:
            self._cap.release()
            self._cap = None
