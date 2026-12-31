from __future__ import annotations

import time

from bridge_interfaces.msg import (
    StepConfig,
    StepConfigReq,
    StepConfigSet,
    StepEnable,
    StepHome,
    StepMove,
    StepStateAll,
)

from robot.internal.hardware import (
    StepMoveType,
    StepperMotionState,
    require_enum,
    require_id,
    require_positive_float,
)

from . import Component


class Steppers(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._step_state: StepStateAll = None
        self._step_config_cache: dict[int, StepConfig] = {}

    def move(self, channel: int, steps: int, timeout_s: float = 5.0) -> None:
        self._robot.system._require_running()
        require_positive_float("timeout_s", timeout_s)
        self._step_enable(channel)
        try:
            if not self._step_move(channel, steps, timeout=timeout_s):
                raise TimeoutError("Stepper move timed out.")
        finally:
            self._step_disable(channel)

    def _on_step_config(self, msg: StepConfig) -> None:
        with self._lock:
            self._step_config_cache[int(msg.stepper_number)] = msg

    def _on_step_state(self, msg: StepStateAll) -> None:
        with self._lock:
            self._step_state = msg

    def _step_enable(self, stepper_id: int) -> None:
        """Enable a stepper motor."""
        stepper_id = require_id("stepper_id", stepper_id, 1, 4)
        msg = StepEnable()
        msg.stepper_number = stepper_id
        msg.enable = True
        self._ros.step_en.publish(msg)

    def _step_disable(self, stepper_id: int) -> None:
        """Disable a stepper motor."""
        stepper_id = require_id("stepper_id", stepper_id, 1, 4)
        msg = StepEnable()
        msg.stepper_number = stepper_id
        msg.enable = False
        self._ros.step_en.publish(msg)

    def _step_move(
        self,
        stepper_id: int,
        steps: int,
        move_type: StepMoveType | int = StepMoveType.RELATIVE,
        blocking: bool = True,
        timeout: float = None,
    ) -> bool:
        """
        Move a stepper motor.
        move_type: 0=absolute, 1=relative.
        Returns True when motion completes, False on timeout.
        """
        stepper_id = require_id("stepper_id", stepper_id, 1, 4)
        move_type = require_enum("move_type", move_type, StepMoveType)
        msg = StepMove()
        msg.stepper_number = stepper_id
        msg.move_type = move_type
        msg.target = int(steps)
        self._ros.step_mv.publish(msg)
        if not blocking:
            return True
        return self._wait_stepper_idle(stepper_id, timeout)

    def _step_home(
        self,
        stepper_id: int,
        direction: int = -1,
        home_velocity: int = 500,
        backoff_steps: int = 50,
        blocking: bool = True,
        timeout: float = None,
    ) -> bool:
        """
        Home a stepper motor against its limit switch.
        Returns True when complete, False on timeout.
        """
        stepper_id = require_id("stepper_id", stepper_id, 1, 4)
        msg = StepHome()
        msg.stepper_number = stepper_id
        msg.direction = direction
        msg.home_velocity = home_velocity
        msg.backoff_steps = backoff_steps
        self._ros.step_hm.publish(msg)
        if not blocking:
            return True
        return self._wait_stepper_idle(stepper_id, timeout)

    def _step_set_config(
        self,
        stepper_id: int,
        max_velocity: int,
        acceleration: int,
    ) -> None:
        """Set speed and acceleration for a stepper motor."""
        stepper_id = require_id("stepper_id", stepper_id, 1, 4)
        msg = StepConfigSet()
        msg.stepper_number = stepper_id
        msg.max_velocity = int(max_velocity)
        msg.acceleration = int(acceleration)
        self._ros.step_cfg.publish(msg)

    def _request_step_config(self, stepper_id: int) -> None:
        """Request current speed/acceleration config for one stepper."""
        stepper_id = require_id("stepper_id", stepper_id, 1, 4)
        msg = StepConfigReq()
        msg.stepper_number = stepper_id
        self._ros.step_cfg_req.publish(msg)

    def get_step_config(self, stepper_id: int) -> StepConfig | None:
        """Return cached config for one stepper, or None if not yet seen."""
        stepper_id = require_id("stepper_id", stepper_id, 1, 4)
        with self._lock:
            return self._step_config_cache.get(stepper_id)

    def get_step_state(self) -> StepStateAll:
        """Return cached stepper motor state."""
        with self._lock:
            return self._step_state

    def _wait_stepper_idle(self, stepper_id: int, timeout: float) -> bool:
        """
        Wait for a stepper command to start, then return to idle.

        This avoids the false-success case where the cached state is already
        idle when the command is sent, but the first non-idle telemetry update
        has not arrived yet.
        """
        stepper_idx = stepper_id - 1
        deadline = time.monotonic() + timeout if timeout else None
        saw_active = False
        time.sleep(0.1)
        while True:
            with self._lock:
                step = self._step_state
            if step is not None:
                motion_state = step.steppers[stepper_idx].motion_state
                if motion_state != int(StepperMotionState.IDLE):
                    saw_active = True
                elif saw_active:
                    return True
            if deadline and time.monotonic() > deadline:
                return False
            time.sleep(0.02)
