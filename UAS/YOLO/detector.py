"""Modul deteksi objek open-vocabulary menggunakan Ultralytics YOLOE."""

from dataclasses import dataclass
from typing import Sequence

import numpy as np
from ultralytics import YOLOE

from config import (
    CONFIDENCE_THRESHOLD,
    DEVICE,
    IMGSZ,
    IOU_THRESHOLD,
    MODEL_PATH,
    PROMPT_TO_INTERNAL_LABEL,
)


@dataclass(frozen=True)
class Detection:
    """Representasi satu objek valid hasil filtering dan NMS YOLOE."""

    internal_label: str
    prompt_label: str
    confidence: float
    bbox_xyxy: tuple[int, int, int, int]


class YOLOEDetector:
    """Wrapper resmi Ultralytics YOLOE dengan text prompting 3 kelas wajib."""

    def __init__(
        self,
        model_path: str = MODEL_PATH,
        prompt_to_label: dict[str, str] | None = None,
        conf: float = CONFIDENCE_THRESHOLD,
        iou: float = IOU_THRESHOLD,
        imgsz: int = IMGSZ,
        device: str | None = DEVICE,
    ) -> None:
        self.model_path = model_path
        self.prompt_to_label = dict(prompt_to_label or PROMPT_TO_INTERNAL_LABEL)
        self.prompts: list[str] = list(self.prompt_to_label.keys())
        self.conf = conf
        self.iou = iou
        self.imgsz = imgsz
        self.device = device

        if len(self.prompts) != 3:
            raise ValueError(
                "Sistem wajib memiliki tepat 3 kelas deteksi: "
                "cell phone, scissors, computer mouse."
            )

        self.model = YOLOE(self.model_path)
        self._configure_text_prompts(self.prompts)

    def _configure_text_prompts(self, prompts: Sequence[str]) -> None:
        """Mengirim daftar kelas target ke API text prompting YOLOE."""
        prompt_list = list(prompts)
        if hasattr(self.model, "get_text_pe"):
            try:
                text_pe = self.model.get_text_pe(prompt_list)
                self.model.set_classes(prompt_list, text_pe)
                return
            except TypeError:
                pass
        self.model.set_classes(prompt_list)

    def _resolve_internal_label(
        self, class_id: int, names_map: dict[int, str] | list[str] | None
    ) -> tuple[str, str] | None:
        """Memetakan class ID output model ke (prompt_label, internal_label)."""
        prompt_label: str | None = None

        if isinstance(names_map, dict) and class_id in names_map:
            prompt_label = str(names_map[class_id])
        elif isinstance(names_map, (list, tuple)) and 0 <= class_id < len(names_map):
            prompt_label = str(names_map[class_id])
        elif 0 <= class_id < len(self.prompts):
            prompt_label = self.prompts[class_id]

        if prompt_label is None:
            return None

        normalized_prompt = prompt_label.strip().lower()
        for expected_prompt, internal_label in self.prompt_to_label.items():
            if normalized_prompt == expected_prompt.lower():
                return expected_prompt, internal_label

        return None

    def detect(self, frame: np.ndarray) -> list[Detection]:
        """Menjalankan inference YOLOE satu kali per frame dan mengembalikan deteksi valid."""
        results = self.model.predict(
            source=frame,
            conf=self.conf,
            iou=self.iou,
            imgsz=self.imgsz,
            device=self.device,
            verbose=False,
        )

        if not results:
            return []

        result = results[0]
        boxes = result.boxes
        if boxes is None or len(boxes) == 0:
            return []

        xyxy_list = boxes.xyxy.cpu().tolist()
        conf_list = boxes.conf.cpu().tolist()
        cls_list = boxes.cls.cpu().tolist()
        names_map = getattr(result, "names", None)

        detections: list[Detection] = []
        for xyxy, confidence, cls_raw in zip(xyxy_list, conf_list, cls_list):
            class_id = int(cls_raw)
            mapped = self._resolve_internal_label(class_id, names_map)
            if mapped is None:
                continue

            prompt_label, internal_label = mapped
            x1, y1, x2, y2 = (int(round(coord)) for coord in xyxy)
            detections.append(
                Detection(
                    internal_label=internal_label,
                    prompt_label=prompt_label,
                    confidence=float(confidence),
                    bbox_xyxy=(x1, y1, x2, y2),
                )
            )

        return detections
