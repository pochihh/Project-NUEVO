"""ROS publishers, subscriptions and the controller state service."""

from __future__ import annotations

import rclpy
from bridge_interfaces import msg
from bridge_interfaces.srv import SetFirmwareState
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


class Communication:
    def __init__(self, node):
        self.node = node
        self._vision_subscription = None
        self._scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1
        )
        self.set_state_client = node.create_client(SetFirmwareState, "/set_firmware_state")
        self.sys_cmd = node.create_publisher(msg.SysCommand, "/sys_cmd", 10)
        self.dc_vel = node.create_publisher(msg.DCSetVelocity, "/dc_set_velocity", 10)
        self.dc_pwm = node.create_publisher(msg.DCSetPwm, "/dc_set_pwm", 10)
        self.dc_pos = node.create_publisher(msg.DCSetPosition, "/dc_set_position", 10)
        self.dc_en = node.create_publisher(msg.DCEnable, "/dc_enable", 10)
        self.dc_home = node.create_publisher(msg.DCHome, "/dc_home", 10)
        self.dc_rst = node.create_publisher(msg.DCResetPosition, "/dc_reset_position", 10)
        self.dc_pid_set = node.create_publisher(msg.DCPidSet, "/dc_pid_set", 10)
        self.dc_pid_req = node.create_publisher(msg.DCPidReq, "/dc_pid_req", 10)
        self.step_en = node.create_publisher(msg.StepEnable, "/step_enable", 10)
        self.step_mv = node.create_publisher(msg.StepMove, "/step_move", 10)
        self.step_hm = node.create_publisher(msg.StepHome, "/step_home", 10)
        self.step_cfg_req = node.create_publisher(msg.StepConfigReq, "/step_config_req", 10)
        self.step_cfg = node.create_publisher(msg.StepConfigSet, "/step_config_set", 10)
        self.srv_en = node.create_publisher(msg.ServoEnable, "/servo_enable", 10)
        self.srv_set = node.create_publisher(msg.ServoSet, "/servo_set", 10)
        self.led = node.create_publisher(msg.IOSetLed, "/io_set_led", 10)
        self.neo = node.create_publisher(msg.IOSetNeopixel, "/io_set_neopixel", 10)
        self.odom_param_req = node.create_publisher(msg.SysOdomParamReq, "/sys_odom_param_req", 10)
        self.odom_param = node.create_publisher(msg.SysOdomParamSet, "/sys_odom_param_set", 10)
        self.odom = node.create_publisher(msg.SysOdomReset, "/sys_odom_reset", 10)
        self.fused_pose = node.create_publisher(msg.FusedPose, "/fused_pose", 10)
        self.obstacle_tracks = node.create_publisher(
            msg.TrackedObstacleArray, "/obstacle_tracks", 10
        )
        self.virtual_target = node.create_publisher(msg.VirtualTarget, "/virtual_target", 10)

    def subscribe(self, robot):
        node = self.node
        node.create_subscription(msg.SystemState, "/sys_state", robot.system._on_sys_state, 10)
        node.create_subscription(msg.SystemPower, "/sys_power", robot.system._on_sys_power, 10)
        node.create_subscription(msg.SystemInfo, "/sys_info_rsp", robot.system._on_sys_info, 10)
        node.create_subscription(
            msg.SystemConfig, "/sys_config_rsp", robot.system._on_sys_config, 10
        )
        node.create_subscription(msg.SystemDiag, "/sys_diag_rsp", robot.system._on_sys_diag, 10)
        node.create_subscription(msg.DCPid, "/dc_pid_rsp", robot.motors._on_dc_pid, 10)
        node.create_subscription(msg.DCStateAll, "/dc_state_all", robot.motors._on_dc_state, 10)
        node.create_subscription(
            msg.StepConfig, "/step_config_rsp", robot.steppers._on_step_config, 10
        )
        node.create_subscription(
            msg.StepStateAll, "/step_state_all", robot.steppers._on_step_state, 10
        )
        node.create_subscription(
            msg.ServoStateAll, "/servo_state_all", robot.servos._on_servo_state, 10
        )
        node.create_subscription(
            msg.SensorKinematics, "/sensor_kinematics", robot.odometry._on_kinematics, 10
        )
        node.create_subscription(
            msg.IOInputState, "/io_input_state", robot._on_io_input, 10
        )
        node.create_subscription(
            msg.IOOutputState, "/io_output_state", robot.leds._on_io_output, 10
        )
        node.create_subscription(
            msg.SysOdomParamRsp, "/sys_odom_param_rsp", robot.odometry._on_odom_param_rsp, 10
        )

        sensors = robot.config.sensors
        if sensors.lidar.enabled:
            self.lidar_world = node.create_publisher(
                msg.LidarWorldPoints, "/lidar_world_points", self._scan_qos
            )
            node.create_subscription(LaserScan, "/scan", robot.lidar._on_lidar, self._scan_qos)
        if sensors.imu.enabled:
            node.create_subscription(msg.SensorImu, "/sensor_imu", robot.imu._on_imu, 10)
        if sensors.gps.enabled:
            node.create_subscription(
                msg.TagDetectionArray, "/tag_detections", robot.gps._on_tag_detections, 10
            )

    def enable_vision(self, callback):
        if self._vision_subscription is None:
            self._vision_subscription = self.node.create_subscription(
                msg.VisionDetectionArray, "/vision/detections", callback, 10
            )

    @staticmethod
    def ok():
        return rclpy.ok()
