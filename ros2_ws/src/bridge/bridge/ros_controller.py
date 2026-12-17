from __future__ import annotations

import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from .bridge_node import BridgeNode


class RosBridgeController:
    """Owns ROS startup and shutdown around the shared bridge runtime."""

    def __init__(self, runtime):
        self._runtime = runtime
        self._node = None
        self._thread = None
        self._executor = None

    def start(self) -> None:
        if not rclpy.ok():
            # Uvicorn owns process signals. Stop spinning before destroying ROS objects.
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self._node = BridgeNode(self._runtime)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True, name="ros2-spin")
        self._thread.start()

    def publish_decoded(self, msg_dict: dict) -> None:
        if self._node is not None:
            self._node.publish_decoded(msg_dict)

    def stop(self) -> None:
        if self._executor is not None:
            self._executor.shutdown()
            self._thread.join()
            self._thread = None
            self._executor = None
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        if rclpy.ok():
            rclpy.shutdown()
