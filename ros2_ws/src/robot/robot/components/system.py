from __future__ import annotations

import threading
import time

from bridge_interfaces.msg import (
    SysCommand,
    SystemConfig,
    SystemDiag,
    SystemInfo,
    SystemPower,
    SystemState,
)
from bridge_interfaces.srv import SetFirmwareState

from robot.internal.hardware import (
    FirmwareState,
)

from . import Component


class System(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._status_received = threading.Event()
        self._sys_power: SystemPower = None
        self._sys_info: SystemInfo = None
        self._sys_config: SystemConfig = None
        self._sys_diag: SystemDiag = None
        self._status = None
        self._status_time = 0.0
        self._started = False
        self._requested = False

    def start(self) -> None:
        self._require_idle()
        if not self._robot.odometry._configure(timeout=2.0):
            raise RuntimeError("Controller did not confirm drive settings.")
        self._require_idle()
        if not self._robot.odometry._odom_confirm_event.is_set():
            raise RuntimeError("Drive settings changed before startup.")
        self._requested = True
        if not self._set_state(FirmwareState.RUNNING):
            raise RuntimeError("Controller did not accept RUNNING.")
        deadline = time.monotonic() + 2
        while self._check_status().state == FirmwareState.IDLE and time.monotonic() < deadline:
            time.sleep(0.02)
        self._started = True
        self._require_running()

    @property
    def state(self) -> str:
        return FirmwareState(self._check_status().state).name

    @property
    def uptime_ms(self) -> int:
        return self._check_status().uptime_ms

    @property
    def error_flags(self) -> int:
        return self._check_status().error_flags

    @property
    def warning_flags(self) -> int:
        return self._check_status().warning_flags

    def power(self) -> dict[str, int] | None:
        """Read the last reported supply voltages in millivolts."""
        with self._lock:
            msg = self._sys_power
        if msg is None:
            return None
        return {
            "battery_mv": msg.battery_mv,
            "rail_5v_mv": msg.rail_5v_mv,
            "servo_rail_mv": msg.servo_rail_mv,
        }

    def _check_status(self):
        with self._lock:
            if self._status is None or time.monotonic() - self._status_time > 2.5:
                raise RuntimeError("No recent /sys_state. Check the bridge and controller.")
            return self._status

    def _require_idle(self):
        status = self._check_status()
        if status.state != FirmwareState.IDLE or status.error_flags:
            raise RuntimeError(
                f"Start requires IDLE with no errors. Current state is {self.state}."
            )

    def _require_running(self):
        if not self._started:
            raise RuntimeError("Call robot.system.start() before commanding motion.")
        status = self._check_status()
        if (
            status.state != FirmwareState.RUNNING
            or status.error_flags
            or not self._robot.odometry._odom_confirm_event.is_set()
        ):
            self._started = False
            raise RuntimeError("Lost RUNNING state or confirmed drive settings.")

    def _send_stop(self) -> None:
        # STOP leaves latched faults intact. The IDLE service can reset them.
        command = SysCommand()
        command.command = 2
        self._ros.sys_cmd.publish(command)
        deadline = time.monotonic() + 2.5
        while self._get_state() == FirmwareState.RUNNING:
            if time.monotonic() >= deadline:
                raise TimeoutError("STOP unconfirmed. Check the controller.")
            time.sleep(0.02)

    def _on_sys_state(self, msg: SystemState) -> None:
        with self._lock:
            self._status = msg
            self._status_time = time.monotonic()
            self._status_received.set()

    def _on_sys_power(self, msg: SystemPower) -> None:
        with self._lock:
            self._sys_power = msg

    def _on_sys_info(self, msg: SystemInfo) -> None:
        with self._lock:
            self._sys_info = msg

    def _on_sys_config(self, msg: SystemConfig) -> None:
        with self._lock:
            self._sys_config = msg

    def _on_sys_diag(self, msg: SystemDiag) -> None:
        with self._lock:
            self._sys_diag = msg

    def _get_state(self) -> int:
        with self._lock:
            return self._status.state if self._status is not None else FirmwareState.INIT

    def _set_state(self, state: FirmwareState, timeout: float = 5.0) -> bool:
        if not self._ros.set_state_client.wait_for_service(timeout_sec=timeout):
            self._ros.node.get_logger().error("set_firmware_state service not available")
            return False
        req = SetFirmwareState.Request()
        req.target_state = int(state)
        req.timeout_sec = float(timeout)
        future = self._ros.set_state_client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        done.wait(timeout=timeout + 1.0)
        if not future.done():
            return False
        result = future.result()
        return result is not None and result.success

    def _get_system_info(self) -> SystemInfo | None:
        """Return cached system information from /sys_info_rsp."""
        with self._lock:
            return self._sys_info

    def _get_system_config(self) -> SystemConfig | None:
        """Return cached system configuration from /sys_config_rsp."""
        with self._lock:
            return self._sys_config

    def _get_system_diag(self) -> SystemDiag | None:
        """Return cached system diagnostics from /sys_diag_rsp."""
        with self._lock:
            return self._sys_diag
