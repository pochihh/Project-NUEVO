from __future__ import annotations

from bridge_interfaces.msg import (
    ServoEnable,
    ServoSet,
    ServoStateAll,
)

from robot.internal.hardware import (
    require_id,
)

from . import Component


class Servos(Component):
    _SERVO_MIN_US = 1000
    _SERVO_MAX_US = 2000

    def __init__(self, robot):
        super().__init__(robot)
        self._servo_state: ServoStateAll = None

    def set_angle(self, channel: int, angle_deg: float) -> None:
        self._robot.system._require_running()
        if not 0 <= angle_deg <= 180:
            raise ValueError("angle_deg must be between 0 and 180")
        self._enable(channel, True)
        msg = ServoSet()
        msg.channel = int(channel)
        span = self._SERVO_MAX_US - self._SERVO_MIN_US
        msg.pulse_us = int(self._SERVO_MIN_US + angle_deg / 180.0 * span)
        self._ros.srv_set.publish(msg)

    def disable(self, channel: int) -> None:
        self._robot.system._require_running()
        self._enable(channel, False)

    def _enable(self, channel: int, enabled: bool) -> None:
        msg = ServoEnable()
        msg.channel = require_id("channel", channel, 1, 16)
        msg.enable = enabled
        self._ros.srv_en.publish(msg)

    def _on_servo_state(self, msg: ServoStateAll) -> None:
        with self._lock:
            self._servo_state = msg

    def _get_servo_state(self) -> ServoStateAll | None:
        """Return cached servo state."""
        with self._lock:
            return self._servo_state
