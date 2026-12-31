import math
import os
import queue
import time
import rclpy
import mujoco
import mujoco.viewer
import numpy as np

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster

from bridge.firmware_state_service import STATE_ERROR, STATE_IDLE, STATE_RUNNING
from bridge.ros_conversions import (
    to_dc_state_all,
    to_io_input_state,
    to_sensor_kinematics,
    to_sys_odom_param_rsp,
    to_system_state,
)
from bridge_interfaces.msg import (
    DCEnable,
    DCSetVelocity,
    DCStateAll,
    IOInputState,
    SensorKinematics,
    SysCommand,
    SysOdomParamReq,
    SysOdomParamRsp,
    SysOdomParamSet,
    SysOdomReset,
    SystemState,
)
from bridge_interfaces.srv import SetFirmwareState
from mujoco_nuevo_bridge.mock_arduino import MockArduino, OdomParams
from mujoco_nuevo_bridge.make_robot import robot_spec
from robot.config import load_profile
from robot.internal.constants import (
    DC_STATE_HZ,
    IO_INPUT_HZ,
    KINEMATICS_HZ,
    SYS_STATE_RUN_HZ,
)
from sensor_msgs.msg import LaserScan

_ZERO_VEC3 = np.zeros(3, dtype=np.float64)
_IDENTITY_MAT9 = np.eye(3, dtype=np.float64).flatten()
_LIDAR_RAY_RGBA = np.array([1.0, 0.2, 0.2, 0.6], dtype=np.float32)
_LIDAR_SCAN_HZ = 10.0


def _quat_to_yaw(qw: float, qx: float, qy: float, qz: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return float(math.atan2(siny_cosp, cosy_cosp))


def _load_model(robot_spec: mujoco.MjSpec, env_path: str | None) -> mujoco.MjModel:
    if not env_path:
        return robot_spec.compile()

    env_spec = mujoco.MjSpec.from_file(env_path)

    # Let the environment override the robot's floor geom and lighting.
    if env_spec.geom("floor") is not None:
        robot_floor = robot_spec.geom("floor")
        if robot_floor is not None:
            robot_spec.delete(robot_floor)

    if env_spec.lights:
        for light in list(robot_spec.lights):
            robot_spec.delete(light)

    frame = robot_spec.worldbody.add_frame()
    robot_spec.attach(env_spec, frame=frame, prefix="env_", suffix="")
    return robot_spec.compile()


class MujocoNuevoBridge(Node):
    def __init__(self):
        super().__init__("mujoco_nuevo_bridge")

        profile = load_profile(self.declare_parameter("robot_config", "").value)
        self.declare_parameter("robot", "")
        self.declare_parameter("env", "env_empty.xml")
        self.declare_parameter("cmd_timeout", 0.4)  # TODO: (MED) match with Arduino
        self.declare_parameter("button_hold_s", 0.2)

        models_dir = os.path.join(
            get_package_share_directory("mujoco_nuevo_bridge"),
            "models",
        )
        custom = self.get_parameter("robot").value
        spec = mujoco.MjSpec.from_file(os.path.join(models_dir, custom)) if custom else robot_spec(profile)
        env_name = str(self.get_parameter("env").value).strip()
        env_path = os.path.join(models_dir, env_name) if env_name else None
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)
        self.button_hold_s = float(self.get_parameter("button_hold_s").value)

        # Load MuJoCo model and data
        self.model = _load_model(spec, env_path)
        self.data = mujoco.MjData(self.model)
        self.dt = self.model.opt.timestep

        self.base_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"
        )
        self.base_free_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, "base_free"
        )

        # qvel / qpos addresses for the base freejoint
        self.base_body_dof_adr = self.model.jnt_dofadr[self.base_free_id]
        self.base_body_qpos_adr = self.model.jnt_qposadr[self.base_free_id]

        # Rangefinder sensors (unclipped in XML; bounded to RPLidar C1 hardware range)
        self.lidar_min_range = profile.sensors.lidar.min_range_mm / 1000
        self.lidar_max_range = profile.sensors.lidar.max_range_mm / 1000
        self._lidar_rays = [
            (int(self.model.sensor_objid[i]), int(self.model.sensor_adr[i]))
            for i in range(self.model.nsensor)
            if self.model.sensor_type[i] == mujoco.mjtSensor.mjSENS_RANGEFINDER
            and self.model.sensor_objtype[i] == mujoco.mjtObj.mjOBJ_SITE
        ]

        # Mock Arduino firmware state (decoupled from ROS 2 and MuJoCo)
        drive = profile.drive
        self.arduino = MockArduino(odom_params=OdomParams(
            wheel_diameter_mm=drive.wheel_diameter_mm,
            wheel_base_mm=drive.wheel_spacing_mm,
            left_motor_number=drive.left.motor,
            right_motor_number=drive.right.motor,
            left_motor_dir_inverted=drive.left.inverted,
            right_motor_dir_inverted=drive.right.inverted,
        ))
        self._pending_buttons: queue.SimpleQueue[int] = queue.SimpleQueue()

        # Optional direct /cmd_vel override (for manual teleop / debug)
        self._target_v = 0.0
        self._target_w = 0.0
        self._last_cmd_vel_s = -math.inf

        # Initial base pose (z taken from XML so wheels sit on floor plane)
        self.x, self.y, self.z = (
            float(v)
            for v in self.model.qpos0[
                self.base_body_qpos_adr : self.base_body_qpos_adr + 3
            ]
        )
        self.theta = self.arduino.odom_params.initial_theta_rad
        self._write_base_pose_to_mujoco(v=0.0, w=0.0)
        mujoco.mj_forward(self.model, self.data)

        # Precompute fixed bin index for each rangefinder ray in the lidar frame
        # (LaserScan spans [-pi, pi) matching rplidar_c1_node and mock_lidar_node)
        self._scan_num_bins = len(self._lidar_rays)
        self._scan_angle_min = -math.pi
        if self._scan_num_bins > 0:
            self._scan_angle_increment = (2.0 * math.pi) / self._scan_num_bins
            self._scan_angle_max = (
                self._scan_angle_min
                + (self._scan_num_bins - 1) * self._scan_angle_increment
            )
        else:
            self._scan_angle_increment = 0.0
            self._scan_angle_max = math.pi

        lidar_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "lidar_body"
        )
        ref_body_id = lidar_body_id if lidar_body_id >= 0 else self.base_body_id
        ref_rot = self.data.xmat[ref_body_id].reshape(3, 3)
        self._lidar_ray_bins: list[tuple[int, int]] = []
        for site_id, adr in self._lidar_rays:
            direction_world = self.data.site_xmat[site_id][2::3]
            direction_local = ref_rot.T @ direction_world
            angle = math.atan2(float(direction_local[1]), float(direction_local[0]))
            idx = (
                round((angle - self._scan_angle_min) / self._scan_angle_increment)
                % self._scan_num_bins
            )
            self._lidar_ray_bins.append((adr, idx))

        # Step counter so simulated time avoids floating-point drift
        self._step_count = 0

        # Rate-gating schedule (in simulated seconds)
        self._next_sys_state_s = 0.0
        self._next_kinematics_s = 0.0
        self._next_dc_state_s = 0.0
        self._next_io_input_s = 0.0
        self._next_scan_s = 0.0

        # Sim / ROS 2 publishers
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Bridge / Arduino telemetry publishers expected by robot_node
        self.sys_state_pub = self.create_publisher(SystemState, "/sys_state", 10)
        self.odom_param_rsp_pub = self.create_publisher(SysOdomParamRsp, "/sys_odom_param_rsp", 10)
        self.sensor_kinematics_pub = self.create_publisher(SensorKinematics, "/sensor_kinematics", 10)
        self.dc_state_pub = self.create_publisher(DCStateAll, "/dc_state_all", 10)
        self.io_input_pub = self.create_publisher(IOInputState, "/io_input_state", 10)

        # LiDAR publisher
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10) if profile.sensors.lidar.enabled else None

        # Firmware state service
        self.create_service(SetFirmwareState, "/set_firmware_state", self.set_firmware_state_cb)

        self.create_subscription(SysCommand, "/sys_cmd", self.stop_cb, 10)

        # Odometry command subscriptions
        self.create_subscription(SysOdomParamReq, "/sys_odom_param_req", self.odom_param_req_cb, 10)
        self.create_subscription(SysOdomParamSet, "/sys_odom_param_set", self.odom_param_set_cb, 10)
        self.create_subscription(SysOdomReset, "/sys_odom_reset", self.odom_reset_cb, 10)

        # DC motor command subscriptions (velocity-only kinematic sim)
        self.create_subscription(DCEnable, "/dc_enable", self.dc_enable_cb, 10)
        self.create_subscription(DCSetVelocity, "/dc_set_velocity", self.dc_set_velocity_cb, 10)

        # Optional direct Twist input for manual teleop / standalone testing
        self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_cb, 10)

    def queue_button_press(self, button_id: int) -> None:
        """Thread-safe queue for momentary button presses (1-based ID)."""
        self._pending_buttons.put(int(button_id))

    def _sim_stamp(self) -> Time:
        sec, nanosec = divmod(round(float(self.data.time) * 1e9), 1_000_000_000)
        return Time(sec=sec, nanosec=nanosec)

    @staticmethod
    def _advance_deadline(next_s: float, sim_time: float, period: float) -> float:
        updated = next_s + period
        if next_s == 0.0 or updated <= sim_time + 1e-9:
            return sim_time + period
        return updated

    def _publish_sys_state(self, stamp: Time) -> None:
        msg = to_system_state(
            self.arduino.system_state_dict(float(self.data.time)), stamp=stamp
        )
        self.sys_state_pub.publish(msg)

    def _publish_odom_param_rsp(self) -> None:
        msg = to_sys_odom_param_rsp(
            self.arduino.odom_params.to_dict(), stamp=self._sim_stamp()
        )
        self.odom_param_rsp_pub.publish(msg)

    def _publish_scan(self, stamp: Time) -> None:
        if self.scan_pub is None or not self._lidar_ray_bins:
            return

        ranges = [math.inf] * self._scan_num_bins
        sensordata = self.data.sensordata
        r_min = self.lidar_min_range
        r_max = self.lidar_max_range
        for adr, idx in self._lidar_ray_bins:
            dist = float(sensordata[adr])
            if r_min <= dist <= r_max and dist < ranges[idx]:
                ranges[idx] = dist

        msg = LaserScan()
        msg.header.stamp = stamp
        msg.header.frame_id = "laser"
        msg.angle_min = self._scan_angle_min
        msg.angle_max = self._scan_angle_max
        msg.angle_increment = self._scan_angle_increment
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / _LIDAR_SCAN_HZ
        msg.range_min = float(r_min)
        msg.range_max = float(r_max)
        msg.ranges = ranges
        msg.intensities = []

        self.scan_pub.publish(msg)


    def _write_base_pose_to_mujoco(self, v: float, w: float) -> None:
        self.data.qpos[self.base_body_qpos_adr : self.base_body_qpos_adr + 7] = [
            self.x,
            self.y,
            self.z,
            math.cos(self.theta * 0.5),
            0.0,
            0.0,
            math.sin(self.theta * 0.5),
        ]
        self.data.qvel[self.base_body_dof_adr : self.base_body_dof_adr + 6] = [
            v * math.cos(self.theta),
            v * math.sin(self.theta),
            0.0,
            0.0,
            0.0,
            w,
        ]

    # ── Service & command callbacks ──────────────────────────────────────────

    def set_firmware_state_cb(
        self, req: SetFirmwareState.Request, rsp: SetFirmwareState.Response
    ) -> SetFirmwareState.Response:
        ok, result_code, message = self.arduino.transition(req.target_state)
        if ok:
            self._publish_sys_state(self._sim_stamp())
            self._next_sys_state_s = 0.0
            self._next_kinematics_s = 0.0

        rsp.success = ok
        rsp.result_code = result_code
        rsp.final_state = self.arduino.state
        rsp.warning_flags = self.arduino.warning_flags
        rsp.error_flags = self.arduino.error_flags
        rsp.message = message
        return rsp

    def stop_cb(self, msg: SysCommand) -> None:
        if msg.command == 2 and self.arduino.state == STATE_RUNNING:
            self.arduino.transition(STATE_IDLE)
            self._publish_sys_state(self._sim_stamp())

    def odom_param_req_cb(self, _msg: SysOdomParamReq) -> None:
        self._publish_odom_param_rsp()

    def odom_param_set_cb(self, msg: SysOdomParamSet) -> None:
        if self.arduino.state != STATE_IDLE:
            return
        self.arduino.odom_params.update(
            wheel_diameter_mm=msg.wheel_diameter_mm,
            wheel_base_mm=msg.wheel_base_mm,
            initial_theta_deg=msg.initial_theta_deg,
            left_motor_number=msg.left_motor_number,
            left_motor_dir_inverted=msg.left_motor_dir_inverted,
            right_motor_number=msg.right_motor_number,
            right_motor_dir_inverted=msg.right_motor_dir_inverted,
        )
        self._publish_odom_param_rsp()

    def odom_reset_cb(self, _msg: SysOdomReset) -> None:
        self.x = 0.0
        self.y = 0.0
        self.theta = self.arduino.odom_params.initial_theta_rad
        self._write_base_pose_to_mujoco(v=0.0, w=0.0)
        mujoco.mj_forward(self.model, self.data)
        self._next_kinematics_s = 0.0  # confirm reset on next publish tick

    def dc_enable_cb(self, msg: DCEnable) -> None:
        self.arduino.set_dc_mode(msg.motor_number, msg.mode, float(self.data.time))

    def dc_set_velocity_cb(self, msg: DCSetVelocity) -> None:
        self.arduino.set_dc_velocity(
            msg.motor_number, msg.target_ticks, float(self.data.time)
        )

    def cmd_vel_cb(self, msg: Twist) -> None:
        self._target_v = float(msg.linear.x)
        self._target_w = float(msg.angular.z)
        self._last_cmd_vel_s = float(self.data.time)

    # ── Simulation step & telemetry publishing ───────────────────────────────

    def compute_kinematics(self) -> None:
        sim_time = float(self.data.time)

        # Apply queued viewer button presses and release expired ones
        while not self._pending_buttons.empty():
            bid = self._pending_buttons.get_nowait()
            self.arduino.press_button(bid, sim_time, hold_s=self.button_hold_s)
        self.arduino.update_buttons(sim_time)

        v, w = self.arduino.step_motors(
            dt=self.dt,
            sim_time_s=sim_time,
            cmd_timeout_s=self.cmd_timeout,
        )
        # Override with /cmd_vel for debugging / teleop
        if (sim_time - self._last_cmd_vel_s) <= self.cmd_timeout:
            v, w = self._target_v, self._target_w

        self.x += v * math.cos(self.theta) * self.dt
        self.y += v * math.sin(self.theta) * self.dt
        self.theta += w * self.dt

        self._write_base_pose_to_mujoco(v=v, w=w)
        self._step_count += 1
        self.data.time = self._step_count * self.dt

    def publish_sim_state(self) -> None:
        sim_time = float(self.data.time)
        stamp = self._sim_stamp()
        ts_us = int(sim_time * 1e6) & 0xFFFFFFFF

        # Publish /clock
        clock_msg = Clock()
        clock_msg.clock = stamp
        self.clock_pub.publish(clock_msg)

        # Ground-truth pose & twist of base_link from MuJoCo
        pos = self.data.xpos[self.base_body_id]
        quat = self.data.xquat[self.base_body_id]  # (w, x, y, z)
        qx, qy, qz, qw = quat[1], quat[2], quat[3], quat[0]

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = float(pos[0])
        t.transform.translation.y = float(pos[1])
        t.transform.translation.z = float(pos[2])
        t.transform.rotation.x = float(qx)
        t.transform.rotation.y = float(qy)
        t.transform.rotation.z = float(qz)
        t.transform.rotation.w = float(qw)
        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header = t.header
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = float(pos[0])
        odom.pose.pose.position.y = float(pos[1])
        odom.pose.pose.position.z = float(pos[2])
        odom.pose.pose.orientation.x = float(qx)
        odom.pose.pose.orientation.y = float(qy)
        odom.pose.pose.orientation.z = float(qz)
        odom.pose.pose.orientation.w = float(qw)

        cvel = self.data.cvel[self.base_body_id]
        odom.twist.twist.angular.x = float(cvel[0])
        odom.twist.twist.angular.y = float(cvel[1])
        odom.twist.twist.angular.z = float(cvel[2])
        odom.twist.twist.linear.x = float(cvel[3])
        odom.twist.twist.linear.y = float(cvel[4])
        odom.twist.twist.linear.z = float(cvel[5])
        self.odom_pub.publish(odom)

        # Publish /scan (10 Hz)
        if sim_time + 1e-9 >= self._next_scan_s:
            self._publish_scan(stamp)
            self._next_scan_s = self._advance_deadline(
                self._next_scan_s, sim_time, 1.0 / _LIDAR_SCAN_HZ
            )

        # Publish /sys_state (10 Hz in RUNNING/ERROR, 1 Hz in IDLE/ESTOP)
        if sim_time + 1e-9 >= self._next_sys_state_s:
            self._publish_sys_state(stamp)
            period = (
                1.0 / SYS_STATE_RUN_HZ
                if self.arduino.state in (STATE_RUNNING, STATE_ERROR)
                else 1.0
            )
            self._next_sys_state_s = self._advance_deadline(
                self._next_sys_state_s, sim_time, period
            )

        # Publish /sensor_kinematics (25 Hz in RUNNING, 10 Hz in IDLE)
        if sim_time + 1e-9 >= self._next_kinematics_s:
            lin_vel = self.data.sensor("body_lin_vel").data
            ang_vel = self.data.sensor("body_ang_vel").data
            sensor_kinematics_data = {
                "x": float(pos[0]) * 1e3,
                "y": float(pos[1]) * 1e3,
                "theta": _quat_to_yaw(qw=qw, qx=qx, qy=qy, qz=qz),
                "vx": float(lin_vel[0]) * 1e3,
                "vy": 0.0,
                "vTheta": float(ang_vel[2]),
                "timestamp": ts_us,
            }
            self.sensor_kinematics_pub.publish(
                to_sensor_kinematics(data=sensor_kinematics_data, stamp=stamp)
            )
            period = (
                1.0 / KINEMATICS_HZ
                if self.arduino.state == STATE_RUNNING
                else 0.1
            )
            self._next_kinematics_s = self._advance_deadline(
                self._next_kinematics_s, sim_time, period
            )

        # Publish /dc_state_all (50 Hz)
        if sim_time + 1e-9 >= self._next_dc_state_s:
            self.dc_state_pub.publish(
                to_dc_state_all(self.arduino.dc_state_all_dict(ts_us), stamp=stamp)
            )
            self._next_dc_state_s = self._advance_deadline(
                self._next_dc_state_s, sim_time, 1.0 / DC_STATE_HZ
            )

        # Publish /io_input_state (50 Hz)
        if sim_time + 1e-9 >= self._next_io_input_s:
            self.io_input_pub.publish(
                to_io_input_state(
                    self.arduino.io_input_state_dict(ts_us), stamp=stamp
                )
            )
            self._next_io_input_s = self._advance_deadline(
                self._next_io_input_s, sim_time, 1.0 / IO_INPUT_HZ
            )

    def draw_lidar_rays(self, scn: mujoco.MjvScene) -> None:
        """Render only in-range lidar hits into viewer.user_scn."""
        ngeom = 0
        for site_id, adr in self._lidar_rays:
            if ngeom >= scn.maxgeom:
                break
            dist = float(self.data.sensordata[adr])
            if not (self.lidar_min_range <= dist <= self.lidar_max_range):
                continue
            origin = self.data.site_xpos[site_id]
            direction = self.data.site_xmat[site_id][2::3]  # local +Z axis in world frame
            end = origin + dist * direction
            geom = scn.geoms[ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_LINE,
                _ZERO_VEC3,
                _ZERO_VEC3,
                _IDENTITY_MAT9,
                _LIDAR_RAY_RGBA,
            )
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_LINE, 2.0, origin, end)
            ngeom += 1
        scn.ngeom = ngeom


def main(args=None):
    rclpy.init(args=args)
    node = MujocoNuevoBridge()

    def on_key(keycode: int) -> None:
        if ord("1") <= keycode <= ord("9"):
            node.queue_button_press(keycode - ord("0"))
        elif keycode == ord("0"):
            node.queue_button_press(10)

    dt = node.model.opt.timestep
    max_lag_s = max(5.0 * dt, 0.05)
    with mujoco.viewer.launch_passive(
        node.model, node.data, key_callback=on_key
    ) as viewer:
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = False
        next_tick = time.monotonic()
        while rclpy.ok() and viewer.is_running():
            rclpy.spin_once(node, timeout_sec=0.0)
            node.compute_kinematics()
            mujoco.mj_forward(node.model, node.data)
            node.publish_sim_state()
            with viewer.lock():
                node.draw_lidar_rays(viewer.user_scn)
            viewer.sync()

            # Pace loop to real-time wall clock without cumulative drift
            next_tick += dt
            now = time.monotonic()
            sleep_s = next_tick - now
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            elif -sleep_s > max_lag_s:
                # Reset schedule after a long stall to avoid an unbounded catch-up burst
                next_tick = now

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
