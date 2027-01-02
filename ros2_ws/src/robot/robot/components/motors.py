from __future__ import annotations

import math
import time

from bridge_interfaces.msg import (
    DCEnable,
    DCHome,
    DCPid,
    DCPidReq,
    DCPidSet,
    DCResetPosition,
    DCSetPosition,
    DCSetPwm,
    DCSetVelocity,
    DCStateAll,
)

from robot.internal.constants import ENCODER_PPR
from robot.internal.hardware import (
    DCMotorMode,
    DCPidLoop,
    require_enum,
    require_finite_float,
    require_id,
)

from . import Component


class Motors(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._dc_state: DCStateAll = None
        self._dc_pid_cache: dict[tuple[int, int], DCPid] = {}
        self._ticks_per_mm = ENCODER_PPR / (math.pi * robot.config.drive.wheel_diameter_mm)

    def set_rpm(self, channel: int, rpm: float) -> None:
        """Set shaft speed in the motor's own direction, independent of wheel geometry."""
        self._robot.system._require_running()
        channel = require_id("channel", channel, 1, 4)
        ticks_s = require_finite_float("rpm", rpm) * (ENCODER_PPR / 60)
        if not -(2**31) <= ticks_s < 2**31:
            raise ValueError("rpm exceeds the controller velocity range")
        self._enable_motor(channel)
        self._send_velocity_ticks(channel, int(ticks_s))

    def disable(self, channel: int) -> None:
        self._robot.system._require_running()
        self._disable_motor(channel)

    def pid(self, channel: int, loop_type: DCPidLoop | int) -> dict[str, float] | None:
        """Read cached controller gains, if available."""
        channel = require_id("channel", channel, 1, 4)
        loop_type = require_enum("loop_type", loop_type, DCPidLoop)
        with self._lock:
            gains = self._dc_pid_cache.get((channel, loop_type))
        if gains is None:
            return None
        return {
            "kp": gains.kp,
            "ki": gains.ki,
            "kd": gains.kd,
            "max_output": gains.max_output,
            "max_integral": gains.max_integral,
        }

    def _on_dc_pid(self, msg: DCPid) -> None:
        with self._lock:
            self._dc_pid_cache[(int(msg.motor_number), int(msg.loop_type))] = msg

    def _on_dc_state(self, msg: DCStateAll) -> None:
        with self._lock:
            self._dc_state = msg

    def _set_motor_pwm(self, motor_id: int, pwm: int) -> None:
        motor_id = require_id("motor_id", motor_id, 1, 4)
        msg = DCSetPwm()
        msg.motor_number = motor_id
        msg.pwm = int(pwm)
        self._ros.dc_pwm.publish(msg)

    def _set_motor_position(
        self,
        motor_id: int,
        ticks: int,
        max_vel_ticks: int = 200,
        blocking: bool = True,
        tolerance_ticks: int = 20,
        timeout: float = None,
    ) -> bool:
        motor_id = require_id("motor_id", motor_id, 1, 4)
        msg = DCSetPosition()
        msg.motor_number = motor_id
        msg.target_ticks = int(ticks)
        msg.max_vel_ticks = int(max_vel_ticks)
        self._ros.dc_pos.publish(msg)
        if not blocking:
            return True
        return self._wait_dc_position(motor_id, ticks, tolerance_ticks, timeout)

    def _enable_motor(
        self,
        motor_id: int,
        mode: DCMotorMode | int = DCMotorMode.VELOCITY,
    ) -> None:
        motor_id = require_id("motor_id", motor_id, 1, 4)
        mode = require_enum("mode", mode, DCMotorMode)
        msg = DCEnable()
        msg.motor_number = motor_id
        msg.mode = mode
        self._ros.dc_en.publish(msg)

    def _disable_motor(self, motor_id: int) -> None:
        motor_id = require_id("motor_id", motor_id, 1, 4)
        msg = DCEnable()
        msg.motor_number = motor_id
        msg.mode = int(DCMotorMode.DISABLED)
        self._ros.dc_en.publish(msg)

    def _home_motor(
        self,
        motor_id: int,
        direction: int = 1,
        home_velocity: int = 100,
        blocking: bool = True,
        timeout: float = None,
    ) -> bool:
        motor_id = require_id("motor_id", motor_id, 1, 4)
        msg = DCHome()
        msg.motor_number = motor_id
        msg.direction = direction
        msg.home_velocity = home_velocity
        self._ros.dc_home.publish(msg)
        if not blocking:
            return True
        return self._wait_dc_not_homing(motor_id, timeout)

    def _reset_motor_position(self, motor_id: int) -> None:
        motor_id = require_id("motor_id", motor_id, 1, 4)
        msg = DCResetPosition()
        msg.motor_number = motor_id
        self._ros.dc_rst.publish(msg)

    def _set_pid_gains(
        self,
        motor_id: int,
        loop_type: DCPidLoop | int,
        kp: float,
        ki: float,
        kd: float,
        max_output: float = 255.0,
        max_integral: float = 1000.0,
    ) -> None:
        motor_id = require_id("motor_id", motor_id, 1, 4)
        loop_type = require_enum("loop_type", loop_type, DCPidLoop)
        msg = DCPidSet()
        msg.motor_number = motor_id
        msg.loop_type = loop_type
        msg.kp = float(kp)
        msg.ki = float(ki)
        msg.kd = float(kd)
        msg.max_output = float(max_output)
        msg.max_integral = float(max_integral)
        self._ros.dc_pid_set.publish(msg)

    def _request_pid(self, motor_id: int, loop_type: DCPidLoop | int) -> None:
        motor_id = require_id("motor_id", motor_id, 1, 4)
        loop_type = require_enum("loop_type", loop_type, DCPidLoop)
        msg = DCPidReq()
        msg.motor_number = motor_id
        msg.loop_type = loop_type
        self._ros.dc_pid_req.publish(msg)

    def _get_dc_state(self) -> DCStateAll | None:
        """Return cached DC motor state (position, velocity, mode, etc.)."""
        with self._lock:
            return self._dc_state

    def _wait_dc_position(self, motor_id: int, target: int, tolerance: int, timeout: float) -> bool:
        motor_idx = motor_id - 1
        deadline = time.monotonic() + timeout if timeout else None
        while True:
            with self._lock:
                dc = self._dc_state
            if dc is not None and abs(dc.motors[motor_idx].position - target) <= tolerance:
                return True
            if deadline and time.monotonic() > deadline:
                return False
            time.sleep(0.02)

    def _wait_dc_not_homing(self, motor_id: int, timeout: float) -> bool:
        motor_idx = motor_id - 1
        deadline = time.monotonic() + timeout if timeout else None
        time.sleep(0.1)
        while True:
            with self._lock:
                dc = self._dc_state
            if dc is not None and dc.motors[motor_idx].mode != int(DCMotorMode.HOMING):
                return True
            if deadline and time.monotonic() > deadline:
                return False
            time.sleep(0.02)

    def _send_motor_velocity_mm(self, motor_id: int, velocity_mm_s: float) -> None:
        self._send_velocity_ticks(motor_id, int(velocity_mm_s * self._ticks_per_mm))

    def _send_velocity_ticks(self, motor_id: int, ticks_s: int) -> None:
        msg = DCSetVelocity()
        msg.motor_number = motor_id
        msg.target_ticks = ticks_s
        self._ros.dc_vel.publish(msg)

    def _ensure_drive_motors_enabled(self) -> None:
        drive = self._robot.config.drive
        with self._lock:
            dc_state = self._dc_state

        for motor_id in (drive.left.motor, drive.right.motor):
            motor_index = motor_id - 1
            try:
                current_mode = dc_state.motors[motor_index].mode
            except (AttributeError, IndexError, TypeError):
                current_mode = None
            if current_mode != int(DCMotorMode.VELOCITY):
                self._enable_motor(motor_id, DCMotorMode.VELOCITY)
