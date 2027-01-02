"""The single robot instance supplied to each program."""

from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING

from .internal.hardware import Unit, require_finite_float

if TYPE_CHECKING:
    from rclpy.node import Node

    from .config import Profile


class Robot:
    def __init__(self, node: Node, profile: Profile):
        # ROS imports stay local so tools can load profiles and algorithms without ROS.
        from .components.drive import Drive
        from .components.io import Buttons, LEDs, Limits
        from .components.motors import Motors
        from .components.navigation import Navigation
        from .components.odometry import Odometry
        from .components.sensors import GPS, IMU, Lidar
        from .components.servos import Servos
        from .components.steppers import Steppers
        from .components.system import System
        from .components.vision import Vision
        from .internal.communication import Communication

        self._config = profile
        self._unit = Unit.MM
        self._lock = threading.Lock()
        self._ros = Communication(node)
        self.system = System(self)
        self.buttons = Buttons(self)
        self.limits = Limits(self)
        self.leds = LEDs(self)
        self.motors = Motors(self)
        self.servos = Servos(self)
        self.steppers = Steppers(self)
        self.odometry = Odometry(self)
        self.lidar = Lidar(self)
        self.imu = IMU(self)
        self.gps = GPS(self)
        self.vision = Vision(self)
        self.drive = Drive(self)
        self.navigation = Navigation(self)
        self._ros.subscribe(self)

    @property
    def config(self) -> Profile:
        return self._config

    def ok(self) -> bool:
        if self.system._requested:
            self.system._require_running()
        else:
            self.system._check_status()
        return self._ros.ok()

    def sleep(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while (remaining := deadline - time.monotonic()) > 0:
            if not self.ok():
                return
            time.sleep(min(remaining, 0.1))

    def _on_io_input(self, msg) -> None:
        with self._lock:
            self.buttons._update(msg.button_mask)
            self.limits._update(msg.limit_mask)

    def _wait_for_event(self, event: threading.Event, timeout_s: float | None) -> bool:
        deadline = None
        if timeout_s is not None:
            timeout_s = require_finite_float("timeout_s", timeout_s)
            if timeout_s < 0:
                raise ValueError("timeout_s cannot be negative")
            deadline = time.monotonic() + timeout_s
        while self.ok():
            if event.is_set():
                return True
            interval = 0.1
            if deadline is not None:
                interval = min(interval, deadline - time.monotonic())
                if interval <= 0:
                    return False
            event.wait(interval)
        return False

    def _shutdown(self) -> None:
        if not self.system._requested:
            return
        self.system._started = self.system._requested = False
        try:
            self.drive._stop_drive()
        finally:
            self.system._send_stop()
