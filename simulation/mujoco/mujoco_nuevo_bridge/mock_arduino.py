from __future__ import annotations

from dataclasses import dataclass, field
import math

from bridge.firmware_state_service import (
    RESULT_REJECTED,
    RESULT_SUCCESS,
    STATE_ERROR,
    STATE_ESTOP,
    STATE_IDLE,
    STATE_RUNNING,
)
from robot.hardware_map import (
    BUTTON_COUNT,
    DCMotorMode,
    INITIAL_THETA_DEG,
    LEFT_WHEEL_DIR_INVERTED,
    LEFT_WHEEL_MOTOR,
    Motor,
    RIGHT_WHEEL_DIR_INVERTED,
    RIGHT_WHEEL_MOTOR,
    WHEEL_BASE,
    WHEEL_DIAMETER,
)

# Not defined in robot/hardware_map.py; matches Robot.ENCODER_PPR (4x mode).
DEFAULT_ENCODER_PPR = 1440


@dataclass
class OdomParams:
    wheel_diameter_mm: float = WHEEL_DIAMETER
    wheel_base_mm: float = WHEEL_BASE
    initial_theta_deg: float = INITIAL_THETA_DEG
    left_motor_number: int = int(LEFT_WHEEL_MOTOR)
    left_motor_dir_inverted: bool = LEFT_WHEEL_DIR_INVERTED
    right_motor_number: int = int(RIGHT_WHEEL_MOTOR)
    right_motor_dir_inverted: bool = RIGHT_WHEEL_DIR_INVERTED
    encoder_ppr: int = DEFAULT_ENCODER_PPR

    @property
    def ticks_per_mm(self) -> float:
        return self.encoder_ppr / (math.pi * self.wheel_diameter_mm)

    @property
    def initial_theta_rad(self) -> float:
        return math.radians(self.initial_theta_deg)

    def update(
        self,
        *,
        wheel_diameter_mm: float,
        wheel_base_mm: float,
        initial_theta_deg: float,
        left_motor_number: int,
        left_motor_dir_inverted: bool,
        right_motor_number: int,
        right_motor_dir_inverted: bool,
    ) -> None:
        self.wheel_diameter_mm = float(wheel_diameter_mm)
        self.wheel_base_mm = float(wheel_base_mm)
        self.initial_theta_deg = float(initial_theta_deg)
        self.left_motor_number = int(left_motor_number)
        self.left_motor_dir_inverted = bool(left_motor_dir_inverted)
        self.right_motor_number = int(right_motor_number)
        self.right_motor_dir_inverted = bool(right_motor_dir_inverted)

    def to_dict(self) -> dict:
        return {
            "wheelDiameterMm": self.wheel_diameter_mm,
            "wheelBaseMm": self.wheel_base_mm,
            "initialThetaDeg": self.initial_theta_deg,
            "leftMotorNumber": self.left_motor_number,
            "leftMotorDirInverted": self.left_motor_dir_inverted,
            "rightMotorNumber": self.right_motor_number,
            "rightMotorDirInverted": self.right_motor_dir_inverted,
        }


@dataclass
class DCMotorSim:
    motor_number: int
    mode: int = int(DCMotorMode.DISABLED)
    fault_flags: int = 0
    position: float = 0.0  # float internally so sub-tick steps accumulate cleanly
    velocity: int = 0
    target_vel: int = 0
    current_ma: int = 0

    def to_dict(self, frame_index: int, timestamp_us: int) -> dict:
        return {
            "frameIndex": frame_index,
            "motorNumber": self.motor_number,
            "mode": self.mode,
            "faultFlags": self.fault_flags,
            "position": int(round(self.position)),
            "velocity": self.velocity,
            "targetPos": 0,
            "targetVel": self.target_vel,
            "pwmOutput": 0,
            "currentMa": self.current_ma,
            "timestamp": timestamp_us,
        }


@dataclass
class MockArduino:
    """In-memory mock of Arduino firmware state, decoupled from ROS 2 and MuJoCo."""

    state: int = STATE_IDLE
    warning_flags: int = 0
    error_flags: int = 0
    runtime_flags: int = 0x1F  # link, I2C, servo, battery, IMU ready
    last_rx_sim_s: float = 0.0
    last_cmd_sim_s: float = 0.0
    odom_params: OdomParams = field(default_factory=OdomParams)
    dc_frame_index: int = 0
    dc_motors: list[DCMotorSim] = field(
        default_factory=lambda: [DCMotorSim(int(m)) for m in Motor]
    )
    button_mask: int = 0
    limit_mask: int = 0
    _button_release_at: dict[int, float] = field(default_factory=dict)

    def set_button(self, button_id: int, pressed: bool) -> None:
        bid = int(button_id)
        if 1 <= bid <= BUTTON_COUNT:
            mask = 1 << (bid - 1)
            if pressed:
                self.button_mask |= mask
            else:
                self.button_mask &= ~mask

    def press_button(self, button_id: int, sim_time_s: float, hold_s: float = 0.2) -> None:
        bid = int(button_id)
        if 1 <= bid <= BUTTON_COUNT:
            self.set_button(bid, True)
            self._button_release_at[bid] = float(sim_time_s) + float(hold_s)

    def update_buttons(self, sim_time_s: float) -> None:
        expired = [bid for bid, t_rel in self._button_release_at.items() if sim_time_s >= t_rel]
        for bid in expired:
            self.set_button(bid, False)
            del self._button_release_at[bid]

    def motor(self, motor_number: int) -> DCMotorSim | None:
        idx = int(motor_number) - 1
        if 0 <= idx < len(self.dc_motors):
            return self.dc_motors[idx]
        return None

    def touch_rx(self, sim_time_s: float, *, is_cmd: bool = True) -> None:
        self.last_rx_sim_s = float(sim_time_s)
        if is_cmd:
            self.last_cmd_sim_s = float(sim_time_s)

    def transition(self, target_state: int) -> tuple[bool, int, str]:
        target = int(target_state)
        cur = self.state
        allowed = (
            target == cur
            or target == STATE_ESTOP
            or (target == STATE_RUNNING and cur == STATE_IDLE)
            or (target == STATE_IDLE and cur in (STATE_RUNNING, STATE_ERROR, STATE_ESTOP))
        )
        if not allowed:
            return False, RESULT_REJECTED, f"Rejected transition {cur} -> {target}"

        self.state = target
        if target != STATE_RUNNING:
            for m in self.dc_motors:
                m.target_vel = 0
                if target == STATE_ESTOP:
                    m.mode = int(DCMotorMode.DISABLED)
        return True, RESULT_SUCCESS, "OK"

    def set_dc_mode(self, motor_number: int, mode: int, sim_time_s: float) -> bool:
        m = self.motor(motor_number)
        if m is None:
            return False
        self.touch_rx(sim_time_s)
        m.mode = int(mode)
        if m.mode == int(DCMotorMode.DISABLED):
            m.target_vel = 0
        return True

    def set_dc_velocity(self, motor_number: int, target_ticks: int, sim_time_s: float) -> bool:
        m = self.motor(motor_number)
        if m is None:
            return False
        self.touch_rx(sim_time_s)
        m.target_vel = int(target_ticks)
        return True

    def step_motors(
        self,
        dt: float,
        sim_time_s: float | None = None,
        cmd_timeout_s: float | None = None,
    ) -> tuple[float, float]:
        """Advance simulated velocity-mode motors and return diff-drive (v_m_s, w_rad_s)."""
        cmd_stale = (
            sim_time_s is not None
            and cmd_timeout_s is not None
            and (sim_time_s - self.last_cmd_sim_s) > cmd_timeout_s
        )

        for m in self.dc_motors:
            if (
                self.state == STATE_RUNNING
                and m.mode == int(DCMotorMode.VELOCITY)
                and not cmd_stale
            ):
                m.velocity = int(m.target_vel)
            else:
                m.velocity = 0
            m.position += m.velocity * dt

        if self.state != STATE_RUNNING:
            return 0.0, 0.0

        p = self.odom_params
        lm = self.motor(p.left_motor_number)
        rm = self.motor(p.right_motor_number)
        if lm is None or rm is None:
            return 0.0, 0.0

        vl_ticks = -lm.velocity if p.left_motor_dir_inverted else lm.velocity
        vr_ticks = -rm.velocity if p.right_motor_dir_inverted else rm.velocity

        ticks_per_mm = p.ticks_per_mm
        vl_m_s = (vl_ticks / ticks_per_mm) * 1e-3
        vr_m_s = (vr_ticks / ticks_per_mm) * 1e-3
        wheel_base_m = p.wheel_base_mm * 1e-3

        v_m_s = 0.5 * (vl_m_s + vr_m_s)
        w_rad_s = (vr_m_s - vl_m_s) / wheel_base_m
        return v_m_s, w_rad_s

    def system_state_dict(self, sim_time_s: float) -> dict:
        uptime_ms = max(0, int(sim_time_s * 1e3)) & 0xFFFFFFFF
        last_rx_ms = max(0, min(65535, int((sim_time_s - self.last_rx_sim_s) * 1e3)))
        last_cmd_ms = max(0, min(65535, int((sim_time_s - self.last_cmd_sim_s) * 1e3)))
        return {
            "state": self.state,
            "warningFlags": self.warning_flags,
            "errorFlags": self.error_flags,
            "runtimeFlags": self.runtime_flags,
            "uptimeMs": uptime_ms,
            "lastRxMs": last_rx_ms,
            "lastCmdMs": last_cmd_ms,
        }

    def dc_state_all_dict(self, timestamp_us: int) -> dict:
        self.dc_frame_index = (self.dc_frame_index + 1) & 0xFFFFFFFF
        return {
            "motors": [
                m.to_dict(self.dc_frame_index, timestamp_us) for m in self.dc_motors
            ]
        }

    def io_input_state_dict(self, timestamp_us: int) -> dict:
        return {
            "buttonMask": self.button_mask,
            "limitMask": self.limit_mask,
            "timestamp": timestamp_us,
        }
