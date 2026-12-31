"""Board channel IDs, wire modes and validation."""

from __future__ import annotations

import math
from enum import Enum, IntEnum


class Unit(Enum):
    MM = 1.0
    INCH = 25.4


class Motor(IntEnum):
    DC_M1 = 1
    DC_M2 = 2
    DC_M3 = 3
    DC_M4 = 4


class Stepper(IntEnum):
    STEPPER_1 = 1
    STEPPER_2 = 2
    STEPPER_3 = 3
    STEPPER_4 = 4


class DCMotorMode(IntEnum):
    DISABLED = 0
    POSITION = 1
    VELOCITY = 2
    PWM = 3
    HOMING = 4


class DCPidLoop(IntEnum):
    POSITION = 0
    VELOCITY = 1


class StepMoveType(IntEnum):
    ABSOLUTE = 0
    RELATIVE = 1


class StepperMotionState(IntEnum):
    IDLE = 0
    ACCEL = 1
    CRUISE = 2
    DECEL = 3
    HOMING = 4


class LEDMode(IntEnum):
    OFF = 0
    ON = 1
    BLINK = 2
    BREATHE = 3
    PWM = 4


class ServoChannel(IntEnum):
    CH_1 = 1
    CH_2 = 2
    CH_3 = 3
    CH_4 = 4
    CH_5 = 5
    CH_6 = 6
    CH_7 = 7
    CH_8 = 8
    CH_9 = 9
    CH_10 = 10
    CH_11 = 11
    CH_12 = 12
    CH_13 = 13
    CH_14 = 14
    CH_15 = 15
    CH_16 = 16


class Button(IntEnum):
    BTN_1 = 1
    BTN_2 = 2
    BTN_3 = 3
    BTN_4 = 4
    BTN_5 = 5
    BTN_6 = 6
    BTN_7 = 7
    BTN_8 = 8
    BTN_9 = 9
    BTN_10 = 10


class Limit(IntEnum):
    LIM_1 = 1
    LIM_2 = 2
    LIM_3 = 3
    LIM_4 = 4
    LIM_5 = 5
    LIM_6 = 6
    LIM_7 = 7
    LIM_8 = 8


class LED(IntEnum):
    RED = 0
    GREEN = 1
    BLUE = 2
    ORANGE = 3
    PURPLE = 4


BUTTON_COUNT = 10
LIMIT_COUNT = 8


class FirmwareState(IntEnum):
    INIT = 0
    IDLE = 1
    RUNNING = 2
    ERROR = 3
    ESTOP = 4


def require_id(name: str, value: int, low: int, high: int) -> int:
    value = int(value)
    if not low <= value <= high:
        raise ValueError(f"{name} must be between {low} and {high}, got {value}")
    return value


def require_enum(name: str, value: int, enum_type: type[IntEnum]) -> int:
    try:
        return int(enum_type(int(value)))
    except (TypeError, ValueError) as exc:
        valid = ", ".join(f"{member.name}={int(member)}" for member in enum_type)
        raise ValueError(f"{name} must be one of: {valid}") from exc


def require_positive_float(name: str, value: float) -> float:
    value = float(value)
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{name} must be a finite positive number, got {value}")
    return value


def require_finite_float(name: str, value: float) -> float:
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite, got {value}")
    return value
