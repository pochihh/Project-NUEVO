# Simulator checks

Run the following commands from the project root on the laptop. Start with the [student walkthrough](../docs/getting-started/laptop.md) for an explanation of the commands. Use the simulator for the synthetic data tests.

## 1 — Check startup and telemetry

```sh
docker compose up --build --wait
docker compose ps
docker compose exec ros2_runtime bash
```

Inside Docker, run the following commands **before opening a browser**.

```sh
ros2 node list
ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --field uptime_ms --once
ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --field uptime_ms --once
ros2 topic echo /scan sensor_msgs/msg/LaserScan --field angle_increment --once
exit
```

Expect one `/bridge`, one `/mock_lidar`, a larger second uptime value and a scan increment in radians. Check [health](http://127.0.0.1:8000/health) for `mock_mode` and `ros2_mode` both true. Sign in to [the dashboard](http://127.0.0.1:8000/) and check for **Simulation** and advancing **Uptime**. Leave the simulator running.

## 2 — ROS2 message types **[Docker]**

```bash
docker compose exec ros2_runtime bash -c \
  "source /ros2_ws/install/setup.bash &&
   ros2 interface show bridge_interfaces/msg/FusedPose &&
   ros2 interface show bridge_interfaces/msg/LidarWorldPoints"
```

**Expected:**
```
std_msgs/Header header
float32 x
float32 y
float32 theta
bool gps_active
---
std_msgs/Header header
float32[] xs
float32[] ys
float32 robot_x
float32 robot_y
float32 robot_theta
```

---

## 3 — Path planner tests

```bash
docker compose exec ros2_runtime python3 -m unittest discover -s src/robot/test -p test_path_planner.py
```

Expect the test report to end with `OK`.

---

## 4 — LiDAR scan math (Bash)

```bash
docker compose exec -T -w /ros2_ws/src/robot ros2_runtime python3 - <<'EOF'
import sys, numpy as np
sys.path.insert(0, '.')
from robot.lidar_scan import LidarConfig, LidarScan

class FakeScan:
    def __init__(self, a, r):
        self.angle_min = a[0]; self.angle_max = a[-1]; self.ranges = r

cfg = LidarConfig(yaw_deg=0.0)
sc = LidarScan(cfg)
pts = sc.process(FakeScan([0.0, 0.1], [1.0, 13.0]))
assert pts.shape == (1, 2) and abs(pts[0,0] - 1000) < 0.5, pts
print("PASS: forward ray 1 m →", pts[0])

pts2 = sc.to_world_frame(np.array([[500., 0.]]), (100., 0., 0.))
assert abs(pts2[0,0] - 600) < 0.1, pts2
print("PASS: world frame shift →", pts2[0])
EOF
```

**Expected:** 2 PASS lines.

---

## 5 — ROS Nodes card **[Docker + browser]**

With the bridge running, open **http://127.0.0.1:8000** → scroll to **RPi Sensors**.

- [ ] "ROS Nodes" card is visible
- [ ] Click to expand — shows a list of nodes
- [ ] Click a node → shows Publishes / Subscribes lists
- [ ] Refreshes automatically every ~0.7 s

---

## 6 — World canvas and GPS card — fake data **[Docker + browser]**

Run in a second terminal while the bridge is running:

```bash
docker compose exec ros2_runtime bash -c \
  "source /ros2_ws/install/setup.bash
   for i in \$(seq 0 30); do
     ros2 topic pub --once /fused_pose bridge_interfaces/msg/FusedPose \
       \"{x: \$((i * 40)).0, y: \$((i * 15)).0, theta: 0.05, gps_active: false}\"
     sleep 0.15
   done"
```

In the browser (**RPi Sensors** section):

- [ ] World canvas appears with a robot dot moving along a trail
- [ ] Fused trail (green) accumulates
- [ ] GPS card shows **NO** in red (gps_active: false)
- [ ] Toggle buttons (Odometry / GPS / Fused / Lidar) show/hide trails

Now publish one pose with `gps_active: true`:

```bash
docker compose exec ros2_runtime bash -c \
  "source /ros2_ws/install/setup.bash &&
   ros2 topic pub --once /fused_pose bridge_interfaces/msg/FusedPose \
     '{x: 500.0, y: 300.0, theta: 0.5, gps_active: true}'"
```

- [ ] GPS card switches to **YES** in green

---

## 7 — Check the browser connection and restart

In the browser developer tools, open **Network**, select **WS** and refresh the dashboard. Select the WebSocket and inspect its messages. Look for `ros_nodes` and the `fused_pose` updates from step 6. Keep the session URL private because it contains a login token.

In the laptop terminal, run `docker compose stop`, then `docker compose up --wait`. Verify that the same account can sign in and uptime starts over. Finish with `docker compose stop`.

## 8 — Physical robot checks

For physical hardware use the [Pi integration guide](../docs/ros2/integration_test.md). Review [new_example.py](src/robot/robot/examples/legacy/new_example.py) before a supervised navigation test. It can move the robot. For external tracking, check the [Jetson setup](src/global_gps/README.md) and verify that the dashboard responds when a tag enters and leaves the camera view.
