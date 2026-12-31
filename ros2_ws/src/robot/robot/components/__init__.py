"""Robot components share a lock for consistent snapshots across ROS callbacks."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from robot import Robot


class Component:
    def __init__(self, robot: Robot):
        self._robot = robot
        self._ros = robot._ros
        self._lock = robot._lock
