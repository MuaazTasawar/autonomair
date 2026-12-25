"""Finds a coloured target in a video frame."""

from dataclasses import dataclass

import cv2
import numpy as np

from autonomair.config import MissionConfig
from autonomair.vision.cameras import Frame


@dataclass(frozen=True)
class Detection:
    cx: int
    cy: int
    area: float
    bbox: tuple[int, int, int, int]


class TargetDetector:
    """Returns the largest blob inside the configured HSV range."""

    def __init__(self, config: MissionConfig, min_area: float = 500) -> None:
        self.lower = np.array(config.target_color_lower, dtype=np.uint8)
        self.upper = np.array(config.target_color_upper, dtype=np.uint8)
        self.min_area = min_area

    def detect(self, frame: Frame) -> Detection | None:
        mask = cv2.inRange(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), self.lower, self.upper)
        # Opening removes specks without shrinking the target.
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8), iterations=2)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area < self.min_area:
            return None
        x, y, w, h = cv2.boundingRect(largest)
        return Detection(cx=x + w // 2, cy=y + h // 2, area=area, bbox=(x, y, w, h))


def annotate(frame: Frame, detection: Detection | None) -> Frame:
    """A copy of the frame with the image centre and any target marked."""
    out = frame.copy()
    height, width = out.shape[:2]
    cv2.drawMarker(out, (width // 2, height // 2), (255, 0, 0), cv2.MARKER_CROSS, 30, 1)
    if detection:
        x, y, w, h = detection.bbox
        cv2.rectangle(out, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.drawMarker(out, (detection.cx, detection.cy), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
    return out
