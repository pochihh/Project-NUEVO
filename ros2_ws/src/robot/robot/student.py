"""The component API passed to programs/main.py."""
import time

import rclpy
from bridge_interfaces.msg import SysCommand

from robot.profile import Profile
from robot.robot import FirmwareState, Robot as Controller


class System:
    def __init__(self, controller, drive):
        self._controller = controller
        self._drive = drive
        self._requested = False
        self._started = False

    def _status(self):
        c = self._controller
        with c._lock:
            if c._status is None or time.monotonic() - c._status_time > 2.5:
                raise RuntimeError("No recent /sys_state. Check the bridge and controller.")
            return c._status

    @property
    def uptime_ms(self) -> int:
        return self._status().uptime_ms

    @property
    def state(self) -> str:
        return FirmwareState(self._status().state).name

    @property
    def error_flags(self) -> int:
        return self._status().error_flags

    @property
    def warning_flags(self) -> int:
        return self._status().warning_flags

    def _require_idle(self):
        status = self._status()
        if status.state != FirmwareState.IDLE or status.error_flags:
            raise RuntimeError(f"Start requires IDLE with no errors. Current state is {self.state}.")

    def start(self) -> None:
        self._require_idle()
        c, d = self._controller, self._drive
        if not c.set_odometry_parameters(
            wheel_diameter=d.wheel_diameter_mm, wheel_base=d.wheel_spacing_mm,
            left_motor_id=d.left.motor, left_motor_dir_inverted=d.left.inverted,
            right_motor_id=d.right.motor, right_motor_dir_inverted=d.right.inverted,
            timeout=2.0,
        ):
            raise RuntimeError("Controller did not confirm drive settings.")
        self._require_idle()
        if not c._odom_confirm_event.is_set():
            raise RuntimeError("Drive settings changed before startup.")
        self._requested = True
        if not c.set_state(FirmwareState.RUNNING):
            raise RuntimeError("Controller did not accept RUNNING.")
        deadline = time.monotonic() + 2
        while self._status().state == FirmwareState.IDLE and time.monotonic() < deadline:
            time.sleep(0.02)
        self._started = True
        self._require_running()
        c._publish_navigation = True

    def _require_running(self):
        if not self._started:
            raise RuntimeError("Call robot.system.start() before commanding motion.")
        status = self._status()
        if (status.state != FirmwareState.RUNNING or status.error_flags
                or not self._controller._odom_confirm_event.is_set()):
            self._started = False
            raise RuntimeError("Lost RUNNING state or confirmed drive settings.")


class _Component:
    def __init__(self, system):
        self._system = system
        self._controller = system._controller


class Buttons(_Component):
    def pressed(self, button: int) -> bool:
        return self._controller.get_button(button)

    def was_pressed(self, button: int) -> bool:
        return self._controller.was_button_pressed(button)


class LEDs(_Component):
    def set(self, led: int, brightness: int) -> None:
        self._controller.set_led(led, brightness)


class Motors(_Component):
    def set_velocity(self, motor: int, speed_mm_s: float) -> None:
        self._system._require_running()
        self._controller._require_finite_float("speed_mm_s", speed_mm_s)
        self._controller.enable_motor(motor)
        self._controller.set_motor_velocity(motor, speed_mm_s)

    def disable(self, motor: int) -> None:
        self._system._require_running()
        self._controller.disable_motor(motor)


class Servos(_Component):
    def set_angle(self, channel: int, angle_deg: float) -> None:
        self._system._require_running()
        if not 0 <= angle_deg <= 180:
            raise ValueError("angle_deg must be between 0 and 180")
        self._controller.enable_servo(channel)
        self._controller.set_servo(channel, angle_deg)

    def disable(self, channel: int) -> None:
        self._system._require_running()
        self._controller.disable_servo(channel)


class Steppers(_Component):
    def move(self, channel: int, steps: int, timeout_s: float = 5.0) -> None:
        self._system._require_running()
        c = self._controller
        c._require_positive_float("timeout_s", timeout_s)
        c.step_enable(channel)
        try:
            if not c.step_move(channel, steps, timeout=timeout_s):
                raise TimeoutError("Stepper move timed out.")
        finally:
            c.step_disable(channel)


class _Position(_Component):
    def _require_pose(self):
        if time.monotonic() - self._controller._pose_time > 0.5:
            raise RuntimeError("No recent /sensor_kinematics.")


class Odometry(_Position):
    def pose(self) -> tuple[float, float, float]:
        self._require_pose()
        return self._controller.get_odometry_pose()

    def reset(self) -> None:
        self._system._require_running()
        self._controller.reset_odometry()
        if not self._controller.wait_for_odometry_reset():
            raise TimeoutError("Odometry reset was not confirmed.")


class Lidar(_Component):
    def active(self) -> bool:
        return time.monotonic() - self._controller._scan_time < 1.0

    def points(self) -> list[tuple[float, float]]:
        if not self.active():
            raise RuntimeError("No recent /scan. Check LiDAR and the robot profile.")
        return self._controller.get_obstacles()


class IMU(_Position):
    def heading_deg(self) -> float:
        self._require_pose()
        return self._controller.get_fused_orientation()


class GPS(_Component):
    def active(self) -> bool:
        return self._controller.is_gps_active()


class Vision(_Component):
    def enable(self) -> None:
        self._controller.enable_vision()

    def active(self) -> bool:
        return self._controller.is_vision_active()

    def detections(self, class_name: str | None = None) -> list:
        return self._controller.get_detections(class_name)


class _Motion(_Position):
    def _move(self, command, *args, timeout_s, lidar=False, **options):
        c = self._controller
        self._system._require_running()
        timeout_s = c._require_positive_float("timeout_s", timeout_s)
        deadline = time.monotonic() + timeout_s

        def check():
            self._system._require_running()
            if time.monotonic() >= deadline:
                raise TimeoutError("Motion timed out.")
            self._require_pose()
            if lidar and time.monotonic() - c._scan_time >= 1.0:
                raise RuntimeError("Obstacle avoidance requires live /scan data.")

        if not c._pose_time:
            c.wait_for_pose_update(timeout=min(timeout_s, 1.0))
        check()
        try:
            handle = command(*args, blocking=False, **options)
            while not handle.wait(0.05):
                check()
            if c._nav_error:
                raise RuntimeError("Motion failed.") from c._nav_error
            check()
        except BaseException:
            c.cancel_motion()
            c.stop()
            raise


class Drive(_Motion):
    def forward(self, distance_mm: float, speed_mm_s: float = 100, timeout_s: float = 10) -> None:
        self._controller._require_positive_float("speed_mm_s", speed_mm_s)
        self._move(self._controller.move_forward, distance_mm, speed_mm_s, 10, timeout_s=timeout_s)

    def turn(self, angle_deg: float, timeout_s: float = 10) -> None:
        self._controller._require_finite_float("angle_deg", angle_deg)
        self._move(self._controller.turn_by, angle_deg, timeout_s=timeout_s)

    def stop(self) -> None:
        self._system._require_running()
        self._controller.stop()


class Navigation(_Motion):
    def pose(self) -> tuple[float, float, float]:
        self._require_pose()
        return self._controller.get_pose()

    def follow_path(self, waypoints_mm: list[tuple[float, float]],
                    speed_mm_s: float = 100, timeout_s: float = 30) -> None:
        self._controller._require_positive_float("speed_mm_s", speed_mm_s)
        for x, y in waypoints_mm:
            self._controller._require_finite_float("x_mm", x)
            self._controller._require_finite_float("y_mm", y)
        self._move(self._controller.purepursuit_follow_path, waypoints_mm, speed_mm_s,
                   150, 25, advance_radius=150, timeout_s=timeout_s)

    def avoid_to(self, x_mm: float, y_mm: float, speed_mm_s: float = 100,
                 timeout_s: float = 30) -> None:
        self._controller._require_positive_float("speed_mm_s", speed_mm_s)
        self._controller._require_finite_float("x_mm", x_mm)
        self._controller._require_finite_float("y_mm", y_mm)
        self._move(self._controller.lapf_to_goal, x_mm, y_mm, speed_mm_s, 25,
                   timeout_s=timeout_s, lidar=True)


class Robot:
    def __init__(self, node, profile: Profile):
        self.config = profile
        c = self._controller = Controller(node, sync_odometry=False)
        self._sys_cmd = node.create_publisher(SysCommand, "/sys_cmd", 10)
        self.system = System(c, profile.drive)
        self.buttons = Buttons(self.system)
        self.leds = LEDs(self.system)
        self.motors = Motors(self.system)
        self.servos = Servos(self.system)
        self.steppers = Steppers(self.system)
        self.odometry = Odometry(self.system)
        self.lidar = Lidar(self.system)
        self.imu = IMU(self.system)
        self.gps = GPS(self.system)
        self.vision = Vision(self.system)
        self.drive = Drive(self.system)
        self.navigation = Navigation(self.system)

        sensors = profile.sensors
        lidar = sensors.lidar
        if lidar.enabled:
            c.set_lidar_mount(lidar.x_mm, lidar.y_mm, lidar.yaw_deg)
            c.set_lidar_filter(lidar.min_range_mm, lidar.max_range_mm)
            c.enable_lidar()
        if sensors.imu.enabled:
            c.enable_imu()
        if sensors.gps.enabled:
            c.set_tracked_tag_id(sensors.gps.tag_id)
            c.set_tag_body_offset(sensors.gps.x_mm, sensors.gps.y_mm)
            c.enable_gps()

    def ok(self) -> bool:
        if self.system._requested:
            self.system._require_running()
        else:
            self.system._status()
        return rclpy.ok()

    def sleep(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while (remaining := deadline - time.monotonic()) > 0:
            if not self.ok():
                return
            time.sleep(min(remaining, 0.1))

    def shutdown(self) -> None:
        if not self.system._requested:
            return
        self.system._requested = self.system._started = False
        c = self._controller
        try:
            c._stop_drive()
        finally:
            # The IDLE service can reset a newly arrived fault. STOP never resets it.
            command = SysCommand()
            command.command = 2
            self._sys_cmd.publish(command)
            deadline = time.monotonic() + 2.5
            while c.get_state() == FirmwareState.RUNNING:
                if time.monotonic() >= deadline:
                    raise TimeoutError("STOP unconfirmed. Check the controller.")
                time.sleep(0.02)
