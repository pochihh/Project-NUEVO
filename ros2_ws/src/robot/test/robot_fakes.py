"""In-memory ROS stand-ins for Robot API tests. No running bridge is required."""
from __future__ import annotations

import importlib
from pathlib import Path
import sys
import types
import unittest
from unittest import mock

package_root = Path(__file__).resolve().parents[1]
if str(package_root) not in sys.path:
    sys.path.insert(0, str(package_root))


class FakePublisher:
    def __init__(self, topic: str) -> None:
        self.topic = topic
        self.published: list[object] = []

    def publish(self, msg: object) -> None:
        self.published.append(msg)


class FakeLogger:
    def info(self, _msg: str, *args, **kwargs) -> None:
        pass

    def error(self, _msg: str, *args, **kwargs) -> None:
        pass

    def warning(self, _msg: str, *args, **kwargs) -> None:
        pass


class FakeFuture:
    def __init__(self) -> None:
        self._done = False
        self._callbacks: list = []

    def add_done_callback(self, callback) -> None:
        self._callbacks.append(callback)

    def done(self) -> bool:
        return self._done

    def result(self):
        return None


class FakeClient:
    def wait_for_service(self, timeout_sec=None) -> bool:
        return True

    def call_async(self, _request) -> FakeFuture:
        return FakeFuture()


class FakeNode:
    def __init__(self) -> None:
        self.publishers: dict[str, FakePublisher] = {}
        self.logger = FakeLogger()

    def create_publisher(self, _msg_type, topic: str, _qos: int) -> FakePublisher:
        publisher = FakePublisher(topic)
        self.publishers[topic] = publisher
        return publisher

    def create_subscription(self, *_args, **_kwargs):
        return None

    def create_client(self, *_args, **_kwargs) -> FakeClient:
        return FakeClient()

    def get_logger(self) -> FakeLogger:
        return self.logger

    def get_clock(self):
        return types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(
                to_msg=lambda: types.SimpleNamespace()
            )
        )


def _install_fake_robot_dependencies() -> None:
    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = type("Node", (), {})
    rclpy.node = rclpy_node
    sys.modules["rclpy"] = rclpy
    sys.modules["rclpy.node"] = rclpy_node

    sensor_msgs = types.ModuleType("sensor_msgs")
    sensor_msgs_msg = types.ModuleType("sensor_msgs.msg")
    sensor_msgs_msg.LaserScan = type("LaserScan", (), {})
    sensor_msgs.msg = sensor_msgs_msg
    sys.modules["sensor_msgs"] = sensor_msgs
    sys.modules["sensor_msgs.msg"] = sensor_msgs_msg

    bridge_interfaces = types.ModuleType("bridge_interfaces")
    bridge_interfaces_msg = types.ModuleType("bridge_interfaces.msg")
    bridge_interfaces_srv = types.ModuleType("bridge_interfaces.srv")

    def make_message(name: str):
        class _Message:
            def __init__(self) -> None:
                self.header = types.SimpleNamespace(stamp=None)
                if name == "TrackedObstacleArray":
                    self.obstacles = []

        _Message.__name__ = name
        return _Message

    # Match the message names available in a fresh checkout, without a ROS build.
    for definition in (package_root.parent / "bridge_interfaces" / "msg").glob("*.msg"):
        name = definition.stem
        setattr(bridge_interfaces_msg, name, make_message(name))

    class SetFirmwareState:
        class Request:
            def __init__(self) -> None:
                self.target_state = 0
                self.timeout_sec = 0.0

    bridge_interfaces_srv.SetFirmwareState = SetFirmwareState
    bridge_interfaces.msg = bridge_interfaces_msg
    bridge_interfaces.srv = bridge_interfaces_srv
    sys.modules["bridge_interfaces"] = bridge_interfaces
    sys.modules["bridge_interfaces.msg"] = bridge_interfaces_msg
    sys.modules["bridge_interfaces.srv"] = bridge_interfaces_srv


def make_kinematics(module, *, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
    msg = module.SensorKinematics()
    msg.x = x
    msg.y = y
    msg.theta = theta
    msg.vx = 0.0
    msg.vy = 0.0
    msg.v_theta = 0.0
    return msg


def make_tag(module, *, x_m: float, y_m: float, tag_id: int = 0):
    """Build a fake TagDetectionArray with one detection (coordinates in metres)."""
    msg = module.TagDetectionArray()
    msg.detections = [types.SimpleNamespace(x=x_m, y=y_m, tag_id=tag_id)]
    return msg


class RobotTestCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        # Keep fake ROS modules local to this test class, including on import failure.
        modules = mock.patch.dict(sys.modules)
        modules.start()
        cls.addClassCleanup(modules.stop)
        _install_fake_robot_dependencies()
        cls.mod = importlib.import_module("robot.robot")
        cls.hardware_map = importlib.import_module("robot.hardware_map")

    def setUp(self) -> None:
        self.node = FakeNode()
        self.robot = self.mod.Robot(self.node)
