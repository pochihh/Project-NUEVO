from __future__ import annotations

import time

from bridge_interfaces.msg import (
    VisionDetectionArray,
)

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

    def detections(self, class_name: str | None = None) -> list[dict[str, object]]:
        """Return the latest cached vision detections.

        Each detection is a dict with keys: class_name, confidence, bbox, attributes.
        """
        with self._lock:
            detections = [dict(det) for det in self._vision_detections]
        if class_name is None:
            return detections
        return [det for det in detections if det.get("class_name") == class_name]

    def has_detection(self, class_name: str, min_confidence: float = 0.0) -> bool:
        """Return True if the latest vision snapshot contains the given class."""
        with self._lock:
            return any(
                det["class_name"] == class_name
                and float(det["confidence"]) >= float(min_confidence)
                for det in self._vision_detections
            )

    def get_detection_attribute(
        self,
        class_name: str,
        attribute_name: str,
        default: str | None = None,
        min_confidence: float = 0.0,
    ) -> str | None:
        """Return the highest-confidence attribute value for a matching detection."""
        best_confidence = -1.0
        best_value = default
        with self._lock:
            for det in self._vision_detections:
                confidence = float(det["confidence"])
                if det["class_name"] != class_name or confidence < float(min_confidence):
                    continue
                attributes = det.get("attributes", {})
                attribute = attributes.get(attribute_name)
                if attribute is None:
                    continue
                if confidence > best_confidence:
                    best_confidence = confidence
                    best_value = str(attribute.get("value", default))
        return best_value

    def get_detection_image_size(self) -> tuple[int, int]:
        """Return the latest vision frame size as (width, height)."""
        with self._lock:
            return self._vision_image_size

    def active(self, timeout_s: float = 1.0) -> bool:
        """Return True if a vision detection message arrived recently."""
        with self._lock:
            last_time = self._vision_last_time
        return last_time > 0.0 and (time.monotonic() - last_time) < float(timeout_s)
