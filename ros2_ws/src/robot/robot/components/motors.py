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

    def set_velocity(self, motor: int, speed_mm_s: float) -> None:
        self._robot.system._require_running()
        speed = require_finite_float("speed_mm_s", speed_mm_s)
        self._enable_motor(motor)
        self._set_motor_velocity(motor, speed)

    def disable(self, motor: int) -> None:
        self._robot.system._require_running()
        self._disable_motor(motor)

    def _on_dc_pid(self, msg: DCPid) -> None:
        with self._lock:
            self._dc_pid_cache[(int(msg.motor_number), int(msg.loop_type))] = msg

    def _on_dc_state(self, msg: DCStateAll) -> None:
        with self._lock:
            self._dc_state = msg

    def _set_motor_pwm(self, motor_id: int, pwm: int) -> None:
        """Raw PWM command, −255 … 255."""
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
        """
        Move a DC motor to an absolute encoder position.
        Returns True when within tolerance, False on timeout.
        """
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
        """Enable a DC motor in the requested firmware mode."""
        motor_id = require_id("motor_id", motor_id, 1, 4)
        mode = require_enum("mode", mode, DCMotorMode)
        msg = DCEnable()
        msg.motor_number = motor_id
        msg.mode = mode
        self._ros.dc_en.publish(msg)

    def _disable_motor(self, motor_id: int) -> None:
        """Disable a DC motor (mode 0)."""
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
        """
        Run a DC motor toward its limit switch for homing.
        direction: +1 or -1
        Returns True when homing completes, False on timeout.
        """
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
        """Zero the encoder position for a DC motor."""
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
        """Set PID gains for a DC motor. loop_type: 0=position, 1=velocity."""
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
        """Request PID parameters from firmware. Response arrives on /dc_pid_rsp."""
        motor_id = require_id("motor_id", motor_id, 1, 4)
        loop_type = require_enum("loop_type", loop_type, DCPidLoop)
        msg = DCPidReq()
        msg.motor_number = motor_id
        msg.loop_type = loop_type
        self._ros.dc_pid_req.publish(msg)

    def get_pid(self, motor_id: int, loop_type: DCPidLoop | int) -> DCPid | None:
        """Return cached PID parameters for one motor/loop pair, or None if unknown."""
        motor_id = require_id("motor_id", motor_id, 1, 4)
        loop_type = require_enum("loop_type", loop_type, DCPidLoop)
        with self._lock:
            return self._dc_pid_cache.get((motor_id, loop_type))

    def get_dc_state(self) -> DCStateAll:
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
        """Wait until a DC motor's mode is no longer 4 (homing)."""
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
        msg = DCSetVelocity()
        msg.motor_number = motor_id
        msg.target_ticks = int(velocity_mm_s * self._ticks_per_mm)
        self._ros.dc_vel.publish(msg)

    def _ensure_drive_motors_enabled(self) -> None:
        """Enable the configured drive motors in velocity mode when needed."""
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

    def _set_motor_velocity(self, motor_id: int, velocity: float) -> None:
        """Command a single DC motor by velocity in user units/s."""
        motor_id = require_id("motor_id", motor_id, 1, 4)
        self._send_motor_velocity_mm(motor_id, velocity * self._robot._unit.value)
