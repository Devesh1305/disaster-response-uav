"""YOLO object detection: returns the largest object in the frame."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np


@dataclass
class Detection:
    box: Tuple[int, int, int, int]  # x1, y1, x2, y2 in the frame passed in
    label: str
    confidence: float
    area_frac: float


class LargestObjectDetector:
    def __init__(self, weights: str = "yolo11n.pt", imgsz: int = 320, conf: float = 0.35) -> None:
        from ultralytics import YOLO  # imported here so tests don't need it

        self.model = YOLO(weights)
        self.imgsz, self.conf = imgsz, conf

    def __call__(self, frame: np.ndarray) -> Optional[Detection]:
        h, w = frame.shape[:2]
        result = self.model(frame, imgsz=self.imgsz, conf=self.conf, verbose=False)[0]
        if len(result.boxes) == 0:
            return None
        xyxy = result.boxes.xyxy.cpu().numpy()
        areas = (xyxy[:, 2] - xyxy[:, 0]) * (xyxy[:, 3] - xyxy[:, 1])
        i = int(np.argmax(areas))
        x1, y1, x2, y2 = (int(v) for v in xyxy[i])
        cls = int(result.boxes.cls[i])
        return Detection(
            (x1, y1, x2, y2),
            result.names.get(cls, str(cls)),
            float(result.boxes.conf[i]),
            float(areas[i] / (w * h)),
        )
