from __future__ import annotations

import runpy
import signal
import sys
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from robot import Robot
from robot.config import load_profile, project_file


class RobotNode(Node):
    def __init__(self, default_program: str) -> None:
        super().__init__("robot")
        program = self.declare_parameter("program", default_program).value
        self.path = project_file("programs", program, ".py")
        profile = load_profile(self.declare_parameter("robot_config", "").value)
        self.robot = Robot(self, profile)
        self.get_logger().info(f"{profile.name} · {self.path}")

    def run(self) -> None:
        sys.path.insert(0, str(self.path.parent))
        try:
            run = runpy.run_path(str(self.path)).get("run")
            if not callable(run):
                raise ValueError(f"{self.path} must define run(robot)")
            if not self.robot.system._status_received.wait(5):
                raise TimeoutError("No /sys_state. Start the bridge before running a program.")
            run(self.robot)
        finally:
            sys.path.pop(0)


def _raise_keyboard_interrupt(signum, frame) -> None:
    raise KeyboardInterrupt()


def main(args=None, *, default_program="main.py") -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = RobotNode(default_program)
    except BaseException:
        rclpy.shutdown()
        raise

    # ROS spin runs in a background thread so main.run() can block freely.
    def _spin() -> None:
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    old_sigint = signal.getsignal(signal.SIGINT)
    old_sigterm = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGINT, _raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)

    try:
        node.run()
    except KeyboardInterrupt:
        node.get_logger().info("Robot program interrupted")
    finally:
        try:
            node.robot.shutdown()
        finally:
            signal.signal(signal.SIGINT, old_sigint)
            signal.signal(signal.SIGTERM, old_sigterm)
            if rclpy.ok():
                rclpy.shutdown()
            spin_thread.join(timeout=2.0)
            node.destroy_node()


def position_fusion_demo():
    main(default_program="diagnostics/position_fusion_demo.py")


def orientation_fusion_demo():
    main(default_program="diagnostics/orientation_fusion_demo.py")


def new_example():
    main(default_program="diagnostics/new_example.py")
