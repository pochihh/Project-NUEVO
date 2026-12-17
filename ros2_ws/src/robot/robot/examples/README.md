# Examples

Current worked examples for the Robot API live in this folder. Older examples
that were kept for reference or release compatibility are under
[`legacy/`](legacy).

---

## How to use an example

Start by reading [user_io.py](user_io.py). The `robot_node.py` entry point imports `robot.main.run(robot)`. In a separate working copy, save your original `main.py` before using an example as its replacement. Review motor, servo and sensor configuration with your instructor.

Use the [supervised test checklist](../../../../../docs/guides/instructors.md) before running any example. On a prepared Pi, restart the container after changing the program, then run `ros2 run robot robot` only inside the container and only when ready for the behavior in `main.py`.

## Active Examples

These are the examples that match the current Robot API surface and current
runtime structure.

| File | Focus |
|------|-------|
| [`manipulation.py`](manipulation.py) | Coordinated actuator control |
| [`motion_basics.py`](motion_basics.py) | FSM loop with non-blocking and blocking drive commands |
| [`pure_pursuit.py`](pure_pursuit.py) | Pure-pursuit waypoint following with optional lidar/GPS |
| [`obstacle_avoidance_apf.py`](obstacle_avoidance_apf.py) | Leashed APF virtual-target goal seeking with lidar |
| [`traffic_light_leds.py`](traffic_light_leds.py) | Vision detections driving simple robot behavior |
| [`user_io.py`](user_io.py) | Button, LED, and NeoPixel interaction patterns |

---

## Compatibility Example

| File | Notes |
|------|-------|
| [`obstacle_avoidance_pp.py`](obstacle_avoidance_pp.py) | Lane-switch obstacle avoidance for comparison with older builds. |
| [`legacy/apf_obstacle_avoidance.py`](legacy/apf_obstacle_avoidance.py) | Older APF path-following example kept as a reference while LAPF becomes the active goal-seeking example. |

This file is intentionally close to the original navigation path and still uses
the legacy internal obstacle-avoidance helpers. Do not treat it as the clean
starting point for new development.

---

## Legacy Examples

Older examples and archived demos were moved to [`legacy/`](legacy). They are
useful as historical reference, but they are not the primary examples for the
current branch. Some are intentionally preserved because they match earlier
hardware configurations.

Notable legacy files:

| File | Notes |
|------|-------|
| [`legacy/buttons_and_leds.py`](legacy/buttons_and_leds.py) | Intro FSM + LED/button example |
| [`legacy/manipulation.py`](legacy/manipulation.py) | Older multi-actuator pick/place example |
| [`legacy/orientation_fusion_demo.py`](legacy/orientation_fusion_demo.py) | Diagnostic plotting demo |
| [`legacy/position_fusion_demo.py`](legacy/position_fusion_demo.py) | Diagnostic plotting demo |

---

## Writing New Examples

Follow the same structure as the active examples:

1. `configure_robot(robot)` for unit/sensor/geometry setup
2. `start_robot(robot)` for ESTOP recovery and `RUNNING` transition
3. one `run(robot)` function
4. a single `while True` tick loop paced by `DEFAULT_FSM_HZ`
5. non-blocking handles or explicit timed states whenever the example must stay responsive

For API details, use:

- [`../API_REFERENCE.md`](../API_REFERENCE.md)
- [Robot overview](../../README.md)
