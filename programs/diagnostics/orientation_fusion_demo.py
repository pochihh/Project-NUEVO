"""Compare orientation estimates with raw odometry and save the plot."""

from __future__ import annotations

import os
import time

import numpy as np
from robot import Robot
from robot.internal.constants import DEFAULT_FSM_HZ

SPIN_ANGLE_DEG = 180.0  # degrees — in-place sweep to record heading fusion
ANGULAR_DEG_S = 20.0  # deg/s — CCW positive
ORIENTATION_FUSION_ALPHA = 1  # complementary-filter magnetometer weight

# Derived motion duration for the in-place spin
_SPIN_DURATION_S = abs(SPIN_ANGLE_DEG / ANGULAR_DEG_S)


_HOST_HOME = "/host_home"
_PLOT_PATH = (
    os.path.join(_HOST_HOME, "orientation_fusion_test_result.png")
    if os.path.isdir(_HOST_HOME)
    else os.path.expanduser("~/orientation_fusion_test_result.png")
)


# Data collection helpers


class _Record:
    """Lightweight ring-buffer replacement — just appends to lists."""

    def __init__(self) -> None:
        self.t: list[float] = []
        self.x: list[float] = []
        self.y: list[float] = []
        self.odom_deg: list[float] = []
        self.fused_deg: list[float] = []

    def append(self, t, x, y, odom_deg, fused_deg) -> None:
        self.t.append(t)
        self.x.append(x)
        self.y.append(y)
        self.odom_deg.append(odom_deg)
        self.fused_deg.append(fused_deg)

    # Convenience: arrays for numpy/matplotlib
    def arrays(self):
        return (
            np.array(self.t),
            np.array(self.x),
            np.array(self.y),
            np.array(self.odom_deg),
            np.array(self.fused_deg),
        )


# In-place spin


def _spin_in_place(robot: Robot, rec: _Record) -> None:
    """Command the robot to spin in place and record sensor data."""
    total_duration = _SPIN_DURATION_S
    period = 1.0 / float(DEFAULT_FSM_HZ)

    robot.system.start()
    robot.odometry.reset()
    fused_deg_0 = robot.imu.heading_deg()
    odom_deg_0 = robot.odometry.pose()[2]

    t_start = time.monotonic()
    next_tick = t_start

    print(
        f"[orientation_fusion_demo] Spinning in place {SPIN_ANGLE_DEG:.0f}°: "
        f"v=0.0 mm/s, ω={ANGULAR_DEG_S:.1f}°/s, α={ORIENTATION_FUSION_ALPHA}\n"
        f"[orientation_fusion_demo] Expected duration: {total_duration:.1f} s"
    )

    while True:
        elapsed = time.monotonic() - t_start
        if elapsed >= total_duration:
            break

        x, y, _ = robot.navigation.pose()
        odom_deg = robot.odometry.pose()[2] - odom_deg_0
        fused_deg = robot.imu.heading_deg() - fused_deg_0
        rec.append(elapsed, x, y, odom_deg, fused_deg)

        robot.drive.set_velocity(0.0, ANGULAR_DEG_S)

        next_tick += period
        sleep_s = next_tick - time.monotonic()
        if sleep_s > 0.0:
            time.sleep(sleep_s)
        else:
            next_tick = time.monotonic()

    robot.drive.stop()
    print("[orientation_fusion_demo] In-place spin complete — stopping.")


# Plotting


def _plot_results(rec: _Record) -> None:
    t, x, y, odom_deg, fused_deg = rec.arrays()

    # Unwrap both heading traces before differencing so the correction is
    # continuous even when either trace crosses the ±180° boundary.
    correction = np.degrees(np.unwrap(np.radians(fused_deg))) - np.degrees(
        np.unwrap(np.radians(odom_deg))
    )

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(15, 5))
    fig.suptitle(
        f"Complementary-filter fusion test  "
        f"(α={ORIENTATION_FUSION_ALPHA}, {SPIN_ANGLE_DEG:.0f}° in-place spin)",
        fontsize=12,
    )

    ax = axes[0]
    ax.plot(t, odom_deg, lw=1.2, label="Odometry θ", color="steelblue")
    ax.plot(t, fused_deg, lw=1.5, label="Fused θ (CF)", color="tomato", linestyle="--")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("heading (°)")
    ax.set_title("Heading: odometry vs fused")
    ax.legend()
    ax.grid(True, alpha=0.3)

    ax = axes[1]
    ax.axhline(0, color="gray", lw=0.8, linestyle=":")
    ax.fill_between(t, correction, alpha=0.3, color="tomato")
    ax.plot(t, correction, lw=1.2, color="tomato", label="fused − odom")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("correction (°)")
    ax.set_title("Fusion correction (fused − odometry)")
    ax.legend()
    ax.grid(True, alpha=0.3)

    plt.tight_layout()

    fig.savefig(_PLOT_PATH, dpi=150)
    plt.close(fig)
    print(f"Plot saved to {_PLOT_PATH}")


def run(robot: Robot) -> None:
    robot.odometry.set_orientation_fusion_alpha(ORIENTATION_FUSION_ALPHA)

    rec = _Record()
    _spin_in_place(robot, rec)
    _plot_results(rec)
