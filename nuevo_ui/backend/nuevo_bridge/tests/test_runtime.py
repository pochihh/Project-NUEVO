import asyncio
import unittest
from unittest.mock import Mock

from nuevo_bridge.runtime import BridgeRuntime
from nuevo_bridge.serial_manager import MockSerialManager
from nuevo_bridge.TLV_TypeDefs import SYS_ODOM_PARAM_REQ, SYS_ODOM_PARAM_SET
from nuevo_bridge.webapp import create_app


class _FakeSerialManager:
    def __init__(self, message_router, ws_manager):
        self.message_router = message_router
        self.ws_manager = ws_manager
        self.sent = []
        self.stats = {"connected": False}
        self._stopped = False
        self.decoded_sink = None

    def set_decoded_message_sink(self, sink) -> None:
        self.decoded_sink = sink

    def send(self, tlv_type, payload) -> None:
        self.sent.append((tlv_type, payload))

    async def run(self) -> None:
        while not self._stopped:
            await asyncio.sleep(0.01)

    def stop(self) -> None:
        self._stopped = True


class _FakeRosController:
    def __init__(self, runtime):
        self.runtime = runtime
        self.started = False
        self.stopped = False
        self.messages = []

    def start(self) -> None:
        self.started = True

    def stop(self) -> None:
        self.stopped = True

    def publish_decoded(self, msg_dict: dict) -> None:
        self.messages.append(msg_dict)


class BridgeRuntimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_mujoco_routes_commands_and_errors_without_serial(self):
        controller = Mock(handles_commands=True, last_command_error="Simulator unavailable")
        controller.handle_command.side_effect = [False, True]
        runtime = BridgeRuntime(
            ros_controller_factory=lambda _: controller,
            serial_manager_factory=_FakeSerialManager,
        )
        await runtime.start()
        try:
            self.assertFalse(runtime.handle_ws_command("sys_cmd", {"command": 1}))
            self.assertEqual(runtime.last_command_error, "Simulator unavailable")
            self.assertTrue(runtime.handle_ws_command("sys_cmd", {"command": 2}))
            controller.handle_command.assert_called_with("sys_cmd", {"command": 2})
            self.assertIsNone(runtime.last_command_error)
            self.assertEqual(runtime.serial_manager.sent, [])
        finally:
            await runtime.stop()

    async def test_plain_runtime_reuses_shared_command_path(self):
        runtime = BridgeRuntime(serial_manager_factory=_FakeSerialManager)
        app = create_app(runtime)
        self.assertIs(app.state.bridge_runtime, runtime)

        await runtime.start()
        try:
            sent = runtime.serial_manager.sent
            self.assertEqual(sent, [])
            ok = runtime.handle_command("sys_cmd", {"command": 2})
            self.assertTrue(ok)
            self.assertEqual(len(sent), 1)
        finally:
            await runtime.stop()

    async def test_invalid_command_surfaces_rejection_reason(self):
        runtime = BridgeRuntime(serial_manager_factory=_FakeSerialManager)

        await runtime.start()
        try:
            ok = runtime.handle_command("dc_enable", {"motorNumber": 0, "mode": 2})
            self.assertFalse(ok)
            self.assertIn("validation failed", runtime.last_command_error)
        finally:
            await runtime.stop()

    async def test_odom_param_set_reaches_wire_with_zero_based_motor_ids(self):
        runtime = BridgeRuntime(serial_manager_factory=_FakeSerialManager)

        await runtime.start()
        try:
            ok = runtime.handle_command("sys_odom_param_set", {
                "wheelDiameterMm": 80.0,
                "wheelBaseMm": 300.0,
                "initialThetaDeg": 45.0,
                "leftMotorNumber": 2,
                "leftMotorDirInverted": True,
                "rightMotorNumber": 4,
                "rightMotorDirInverted": False,
            })
            self.assertTrue(ok)
            self.assertEqual(len(runtime.serial_manager.sent), 2)
            tlv_type, payload = runtime.serial_manager.sent[0]
            self.assertEqual(tlv_type, SYS_ODOM_PARAM_SET)
            self.assertEqual(payload.leftMotorId, 1)
            self.assertEqual(payload.rightMotorId, 3)
            self.assertEqual(payload.leftMotorDirInverted, 1)
            self.assertEqual(payload.rightMotorDirInverted, 0)
            self.assertEqual(payload.wheelDiameterMm, 80.0)
            self.assertEqual(payload.wheelBaseMm, 300.0)
            self.assertEqual(payload.initialThetaDeg, 45.0)
            follow_up_type, follow_up_payload = runtime.serial_manager.sent[1]
            self.assertEqual(follow_up_type, SYS_ODOM_PARAM_REQ)
            self.assertEqual(follow_up_payload.target, 0xFF)
        finally:
            await runtime.stop()

    async def test_odom_param_req_reaches_wire(self):
        runtime = BridgeRuntime(serial_manager_factory=_FakeSerialManager)

        await runtime.start()
        try:
            ok = runtime.handle_command("sys_odom_param_req", {"target": 0xFF})
            self.assertTrue(ok)
            tlv_type, payload = runtime.serial_manager.sent[-1]
            self.assertEqual(tlv_type, SYS_ODOM_PARAM_REQ)
            self.assertEqual(payload.target, 0xFF)
        finally:
            await runtime.stop()

    async def test_mock_actuator_telemetry(self):
        runtime = BridgeRuntime(serial_manager_factory=MockSerialManager)
        await runtime.start()
        try:
            await asyncio.sleep(0)
            serial = runtime.serial_manager
            self.assertTrue(runtime.handle_command("servo_enable", {"channel": 1, "enable": 1}))
            self.assertTrue(runtime.handle_command("servo_set", {"channel": 1, "pulseUs": 1450}))
            serial._gen_servo_status_all()
            self.assertEqual(serial.arduino.servo_pulses[0], 1450)
            stepper = serial.arduino.steppers[0]
            stepper.enabled = True
            for target in (200, -10):
                stepper.target = target
                for _ in range(300):
                    stepper.update(0.01)
                self.assertEqual(stepper.position, target)
        finally:
            await runtime.stop()

    async def test_idle_simulator_publishes_operator_taps_and_releases(self):
        controller = _FakeRosController(None)
        runtime = BridgeRuntime(
            ros_controller_factory=lambda _: controller,
            serial_manager_factory=MockSerialManager,
        )
        serial = runtime.serial_manager
        serial.arduino.update(2.1)  # Finish simulated boot in IDLE.
        await runtime.start()
        try:
            for button in (1, 2):
                serial.mock_button_tap(Mock(button_mask=button))
                await asyncio.sleep(0.4)
                values = [m["data"]["buttonMask"] & 3 for m in controller.messages
                          if m["topic"] == "io_input_state"]
                self.assertIn(button, values)
                self.assertEqual(values[-1], 0)
                controller.messages.clear()
        finally:
            await runtime.stop()

    async def test_simulator_publishes_to_ros_without_a_browser(self):
        controller = _FakeRosController(None)
        runtime = BridgeRuntime(
            ros_controller_factory=lambda _: controller,
            serial_manager_factory=MockSerialManager,
        )
        await runtime.start()
        try:
            await asyncio.sleep(0)  # The first state triggers bootstrap queries before shutdown.
            runtime.serial_manager._gen_sys_state()
            runtime.serial_manager._gen_io_output_state()
            topics = [msg["topic"] for msg in controller.messages]
            self.assertEqual(topics.count("sys_state"), 1)
            self.assertEqual(topics.count("io_output_state"), 1)
        finally:
            await runtime.stop()

    async def test_ros_mode_attaches_external_message_sink(self):
        controllers = []

        def _factory(runtime):
            controller = _FakeRosController(runtime)
            controllers.append(controller)
            return controller

        runtime = BridgeRuntime(
            ros_controller_factory=_factory,
            serial_manager_factory=_FakeSerialManager,
        )

        await runtime.start()
        try:
            self.assertEqual(len(controllers), 1)
            controller = controllers[0]
            self.assertTrue(controller.started)
            self.assertIs(runtime.serial_manager.decoded_sink, controller)
        finally:
            await runtime.stop()

        self.assertTrue(controllers[0].stopped)
