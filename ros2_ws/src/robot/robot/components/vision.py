from __future__ import annotations

import time
from copy import deepcopy

from bridge_interfaces.msg import VisionDetectionArray

from . import Component


class Vision(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._vision_detections: list[dict[str, object]] = []
        self._vision_image_size: tuple[int, int] = (0, 0)
        self._vision_last_time: float = 0.0

    def enable(self) -> None:
        """Subscribe to /vision/detections and start caching vision results."""
        self._ros.enable_vision(self._on_vision_detections)

    def active(self) -> bool:
        with self._lock:
            return self._has_frame()

    def detections(self, class_name: str | None = None) -> list[dict[str, object]]:
        """Return a snapshot of the latest frame, optionally filtered by class."""
        detections, _ = self._frame()
        return [
            deepcopy(d) for d in detections if class_name is None or d["class_name"] == class_name
        ]

    def has_detection(self, class_name: str, min_confidence: float = 0.0) -> bool:
        detections, _ = self._frame()
        return any(
            d["class_name"] == class_name and d["confidence"] >= min_confidence
            for d in detections
        )

    def attribute(
        self,
        class_name: str,
        attribute_name: str,
        default: str | None = None,
        min_confidence: float = 0.0,
    ) -> str | None:
        """Read an attribute from the most confident matching detection."""
        detections, _ = self._frame()
        candidates = (
            d
            for d in detections
            if d["class_name"] == class_name
            and d["confidence"] >= min_confidence
            and attribute_name in d["attributes"]
        )
        best = max(candidates, key=lambda d: d["confidence"], default=None)
        return default if best is None else best["attributes"][attribute_name]["value"]

    def image_size(self) -> tuple[int, int]:
        _, size = self._frame()
        return size

    def _has_frame(self) -> bool:
        return self._vision_last_time > 0 and time.monotonic() - self._vision_last_time < 1.0

    def _frame(self):
        with self._lock:
            if not self._has_frame():
                raise RuntimeError("No recent /vision/detections. Check the vision publisher.")
            return self._vision_detections, self._vision_image_size

    def _on_vision_detections(self, msg: VisionDetectionArray) -> None:
        detections: list[dict[str, object]] = []
        for det in msg.detections:
            attribute_scores = list(det.attribute_scores)
            attributes: dict[str, object] = {}
            for index, name in enumerate(det.attribute_names):
                value = det.attribute_values[index] if index < len(det.attribute_values) else ""
                score = attribute_scores[index] if index < len(attribute_scores) else None
                attributes[name] = {"value": value, "score": score}
            detections.append(
                {
                    "class_name": det.class_name,
                    "confidence": float(det.confidence),
                    "bbox": {
                        "x": int(det.x),
                        "y": int(det.y),
                        "width": int(det.width),
                        "height": int(det.height),
                    },
                    "attributes": attributes,
                }
            )

        with self._lock:
            self._vision_detections = detections
            self._vision_image_size = (int(msg.image_width), int(msg.image_height))
            self._vision_last_time = time.monotonic()
