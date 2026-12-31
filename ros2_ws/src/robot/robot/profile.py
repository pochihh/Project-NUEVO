"""One differential-drive profile for the robot node and both simulators."""
from dataclasses import dataclass, fields, is_dataclass
import math
import os
from pathlib import Path

import yaml


ROOT = Path(os.environ.get("NUEVO_ROOT", Path(__file__).resolve().parents[4]))
SESSION = Path("/run/nuevo-robot.yaml")


@dataclass(frozen=True)
class Chassis:
    length_mm: float
    width_mm: float


@dataclass(frozen=True)
class Wheel:
    motor: int
    inverted: bool


@dataclass(frozen=True)
class Drive:
    type: str
    wheel_diameter_mm: float
    wheel_spacing_mm: float
    left: Wheel
    right: Wheel


@dataclass(frozen=True)
class Lidar:
    enabled: bool
    x_mm: float
    y_mm: float
    yaw_deg: float
    min_range_mm: float
    max_range_mm: float


@dataclass(frozen=True)
class Imu:
    enabled: bool


@dataclass(frozen=True)
class Gps:
    enabled: bool
    tag_id: int
    x_mm: float
    y_mm: float


@dataclass(frozen=True)
class Sensors:
    lidar: Lidar
    imu: Imu
    gps: Gps


@dataclass(frozen=True)
class Profile:
    name: str
    chassis: Chassis
    drive: Drive
    sensors: Sensors

    def __post_init__(self):
        d = self.drive
        if not self.name.strip():
            raise ValueError("name cannot be blank")
        if d.type != "differential":
            raise ValueError("drive.type must be differential")
        if min(self.chassis.length_mm, self.chassis.width_mm,
               d.wheel_diameter_mm, d.wheel_spacing_mm) <= 0:
            raise ValueError("Chassis and wheel dimensions must be positive")
        if d.left.motor == d.right.motor or not all(1 <= w.motor <= 4 for w in (d.left, d.right)):
            raise ValueError("Use distinct left and right motor numbers from 1 to 4")
        lidar = self.sensors.lidar
        if not 0 <= lidar.min_range_mm < lidar.max_range_mm:
            raise ValueError("LiDAR requires 0 <= min_range_mm < max_range_mm")
        if self.sensors.gps.tag_id < 0:
            raise ValueError("gps.tag_id must be nonnegative")


class _ProfileLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        keys = set()
        for key, _ in node.value:
            if not isinstance(key, yaml.ScalarNode) or key.value in keys:
                raise ValueError(f"Invalid or repeated key at line {key.start_mark.line + 1}")
            keys.add(key.value)
        return super().construct_mapping(node, deep)


def _decode(kind, value, key):
    if is_dataclass(kind):
        if not isinstance(value, dict):
            raise ValueError(f"{key} must be a mapping")
        expected = {f.name for f in fields(kind)}
        if missing := expected - value.keys():
            raise ValueError(f"{key} missing: {', '.join(sorted(missing))}")
        if extra := value.keys() - expected:
            raise ValueError(f"{key} unknown fields: {', '.join(map(str, extra))}")
        return kind(**{f.name: _decode(f.type, value[f.name], f"{key}.{f.name}")
                       for f in fields(kind)})
    if kind is float and type(value) in (int, float) and math.isfinite(value):
        return float(value)
    if kind is not float and type(value) is kind:
        return value
    raise ValueError(f"{key} must be a finite number" if kind is float else
                     f"{key} must be a {kind.__name__}")


def project_file(folder: str, name: str, suffix: str) -> Path:
    root = (ROOT / folder).resolve()
    path = (root / name).resolve()
    if Path(name).is_absolute() or not path.is_relative_to(root) or path.suffix != suffix:
        raise ValueError(f"Select a relative {suffix} file inside {folder}/")
    if not path.is_file():
        raise FileNotFoundError(path)
    return path


def load_profile(name: str = "", *, start_session: bool = False) -> Profile:
    selected = os.getenv("NUEVO_ROBOT_CONFIG")
    if selected and name and selected != name:
        raise ValueError(f"Session uses {selected}. Select {name} at Compose startup instead.")
    path = project_file("robots", name or selected or "my_robot.yaml", ".yaml")
    content = path.read_bytes()
    try:
        profile = _decode(Profile, yaml.load(content, Loader=_ProfileLoader), path.name)
    except (ValueError, yaml.YAMLError) as exc:
        raise ValueError(f"Invalid robot profile {path}: {exc}") from exc
    if start_session:
        SESSION.write_bytes(content)
    elif selected and SESSION.exists() and SESSION.read_bytes() != content:
        raise ValueError(f"{path} changed. Restart the Compose service to reload the robot.")
    return profile


if __name__ == "__main__":
    print(f"Robot profile: {load_profile(start_session=True).name}")
