#!/bin/bash
# Build the mounted workspace, then pass process control to ROS launch.
set -e
source /opt/ros/jazzy/setup.bash
cd /ros2_ws

read -ra packages <<< "${NUEVO_ROS_PACKAGES:-robot sensors bridge bridge_interfaces vision rplidar_ros}"
options=()
if [[ "${NUEVO_MOCK:-0}" == 1 ]]; then
    # The simulator supplies /scan without the hardware driver.
    options+=(--packages-ignore rplidar_ros)
fi
colcon build --symlink-install "${options[@]}" --packages-select "${packages[@]}" \
    --cmake-args -DBUILD_TESTING=OFF
source /ros2_ws/install/setup.bash
if [[ -n "${NUEVO_ROBOT_CONFIG:-}" ]]; then
    python3 -m robot.profile
fi
exec "$@"
