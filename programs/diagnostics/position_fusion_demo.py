"""Compare position estimates with raw odometry and save the plot."""

from __future__ import annotations

import math
import os
import time

import numpy as np
from robot import Robot
from robot.internal.constants import DEFAULT_FSM_HZ

DRIVE_DISTANCE_MM = 1000.0  # mm — distance to drive once inside GPS range
DRIVE_SPEED_MM_S = 100.0  # mm/s forward speed
POSITION_FUSION_ALPHA = 1  # GPS weight for complementary filter (0–1); tune this
GPS_SEARCH_EXTRA_MM = 2000.0  # mm — extra distance to drive past DRIVE_DISTANCE_MM
#       searching for GPS if not yet acquired; set to 0
#       to disable the extension and stop at DRIVE_DISTANCE_MM
#       regardless of GPS status.

_HOST_HOME = "/host_home"
_PLOT_PATH = (
    os.path.join(_HOST_HOME, "position_fusion_test_result.png")
    if os.path.isdir(_HOST_HOME)
    else os.path.expanduser("~/position_fusion_test_result.png")
)


# Data collection


class _Record:
    def __init__(self) -> None:
        self.t: list[float] = []
        self.odom_x: list[float] = []
        self.odom_y: list[float] = []
        self.fused_x: list[float] = []
        self.fused_y: list[float] = []
        self.gps_active: list[bool] = []

    def append(self, t, odom_x, odom_y, fused_x, fused_y, gps_active) -> None:
        self.t.append(t)
        self.odom_x.append(odom_x)
        self.odom_y.append(odom_y)
        self.fused_x.append(fused_x)
        self.fused_y.append(fused_y)
        self.gps_active.append(gps_active)

    def arrays(self):
        return (
            np.array(self.t),
            np.array(self.odom_x),
            np.array(self.odom_y),
            np.array(self.fused_x),
            np.array(self.fused_y),
            np.array(self.gps_active, dtype=bool),
        )


# Straight-line drive


def _drive_straight(robot: Robot, rec: _Record) -> None:
    """Drive forward, recording every tick.

    Stopping logic
    --------------
    * Normal case (GPS acquired before or during the drive): stop once odometry
      reports that the robot has travelled DRIVE_DISTANCE_MM *since GPS was first
      acquired*.  This guarantees at least DRIVE_DISTANCE_MM of fused-vs-odometry
      comparison data in the plot.
    * Robot starts outside GPS range: if GPS has not been acquired by the time
      the robot has driven DRIVE_DISTANCE_MM from the start, keep driving up to
      GPS_SEARCH_EXTRA_MM more millimetres while looking for GPS coverage.  As
      soon as GPS is found the DRIVE_DISTANCE_MM countdown restarts from that
      point.
    * Safety cap: stop unconditionally at DRIVE_DISTANCE_MM + GPS_SEARCH_EXTRA_MM
      from the start with a clear warning when GPS was never found.
    """
    period = 1.0 / float(DEFAULT_FSM_HZ)

    robot.system.start()
    robot.odometry.reset()
    odom_x0, odom_y0, _ = robot.odometry.pose()
    fused_x0, fused_y0, _ = robot.navigation.pose()

    t_start = time.monotonic()
    next_tick = t_start
    odom_x = odom_x0
    odom_y = odom_y0
    gps_aligned = False

    # Odometry position at the moment GPS was first acquired.
    gps_acq_odom_x = odom_x0
    gps_acq_odom_y = odom_y0
    warned_no_gps = False
    max_dist = DRIVE_DISTANCE_MM + GPS_SEARCH_EXTRA_MM
    # X plot references — reset on the first recording tick after GPS aligns so
    # the X panel shows drift *since GPS activation*, not the GPS-frame
    # translation offset.  Y is already relative (robot drives in +Y from
    # the start, so odom_y0 / fused_y0 captured at start are the correct
    # references).  X stays near 0 throughout, so the GPS X-frame offset
    # would otherwise dominate the lateral-drift panel.
    plot_odom_x0 = odom_x0
    plot_fused_x0 = fused_x0
    gps_x_ref_set = False

    print(
        f"[position_fusion_demo] Driving in world-Y direction for {DRIVE_DISTANCE_MM:.0f} mm "
        f"at {DRIVE_SPEED_MM_S:.0f} mm/s  alpha={POSITION_FUSION_ALPHA}\n"
        f"[position_fusion_demo] The measurement distance starts at the first GPS fix.\n"
        f"[position_fusion_demo] If GPS is not acquired within {DRIVE_DISTANCE_MM:.0f} mm, "
        f"the robot will continue up to {GPS_SEARCH_EXTRA_MM:.0f} mm further to find "
        f"GPS coverage (total cap: {max_dist:.0f} mm)."
        if GPS_SEARCH_EXTRA_MM > 0
        else f"[position_fusion_demo] Driving in world-Y direction for {DRIVE_DISTANCE_MM:.0f} mm "
        f"at {DRIVE_SPEED_MM_S:.0f} mm/s  alpha={POSITION_FUSION_ALPHA}"
    )

    deadline = t_start + 2 * max_dist / DRIVE_SPEED_MM_S + 2
    while True:
        if time.monotonic() >= deadline:
            raise TimeoutError("Position test exceeded its drive time limit.")
        robot.odometry.wait_for_pose_update(timeout=period * 2)

        odom_x, odom_y, _ = robot.odometry.pose()

        gps_on = robot.gps.active()
        if gps_on and not gps_aligned:
            gps_aligned = True
            gps_acq_odom_x = odom_x
            gps_acq_odom_y = odom_y

        fused_x_mm, fused_y_mm, _ = robot.navigation.pose()

        # On the first recording tick after GPS aligns, re-zero the X references
        # so the lateral-drift panel shows drift relative to the GPS-activation
        # point, not the GPS-frame X translation.
        if gps_aligned and not gps_x_ref_set:
            plot_odom_x0 = odom_x
            plot_fused_x0 = fused_x_mm
            gps_x_ref_set = True
            print(
                f"[position_fusion_demo] GPS X reference set: "
                f"odom_x={odom_x:.1f} mm, fused_x={fused_x_mm:.1f} mm "
                f"(GPS X offset absorbed = {fused_x_mm - odom_x:.1f} mm)"
            )

        elapsed = time.monotonic() - t_start
        # Record X relative to the GPS-activation reference (removes GPS-frame
        # X translation); record Y relative to the test-start position (captures
        # the full forward progress from rest).
        rec.append(
            elapsed,
            odom_x - plot_odom_x0,
            odom_y - odom_y0,
            fused_x_mm - plot_fused_x0,
            fused_y_mm - fused_y0,
            gps_on,
        )

        dist_traveled = math.hypot(odom_x - odom_x0, odom_y - odom_y0)

        # Distance driven since GPS was first acquired (reset when GPS is found
        # mid-drive so that we always record DRIVE_DISTANCE_MM of comparison data).
        dist_since_gps = math.hypot(odom_x - gps_acq_odom_x, odom_y - gps_acq_odom_y)

        if gps_aligned and dist_since_gps >= DRIVE_DISTANCE_MM:
            # Driven DRIVE_DISTANCE_MM inside GPS range — primary stop.
            break

        if dist_traveled >= max_dist:
            # Safety cap: hit total distance limit before completing the run.
            if gps_aligned:
                print(
                    f"[position_fusion_demo] WARNING — GPS coverage ended before "
                    f"{DRIVE_DISTANCE_MM:.0f} mm of fused data could be collected. "
                    f"Increase GPS_SEARCH_EXTRA_MM or reposition the robot closer to the tag."
                )
            else:
                print(
                    f"[position_fusion_demo] WARNING — GPS was never acquired during the "
                    f"{max_dist:.0f} mm drive. The fused position equals raw odometry "
                    f"throughout; no fusion comparison is available in the plot."
                )
            break

        # Warn once when the primary distance is passed without GPS.
        if (
            GPS_SEARCH_EXTRA_MM > 0
            and not gps_aligned
            and not warned_no_gps
            and dist_traveled >= DRIVE_DISTANCE_MM
        ):
            print(
                f"[position_fusion_demo] GPS not yet acquired at {dist_traveled:.0f} mm. "
                f"Continuing up to {GPS_SEARCH_EXTRA_MM:.0f} mm more to find GPS "
                f"coverage…"
            )
            warned_no_gps = True

        robot.drive.set_velocity(DRIVE_SPEED_MM_S, 0.0)

        next_tick += period
        sleep_s = next_tick - time.monotonic()
        if sleep_s > 0.0:
            time.sleep(sleep_s)
        else:
            next_tick = time.monotonic()

    t_end = time.monotonic()
    robot.drive.stop()
    print(
        f"[position_fusion_demo] Done — travelled {dist_traveled:.1f} mm in {t_end - t_start:.1f} s"
    )


# Plotting


def _shade_gps_regions(ax, t: np.ndarray, gps_active: np.ndarray) -> None:
    """Shade time periods when GPS was active green."""
    in_region = False
    t_start = 0.0
    for i, active in enumerate(gps_active):
        if active and not in_region:
            t_start = t[i]
            in_region = True
        elif not active and in_region:
            ax.axvspan(t_start, t[i], alpha=0.15, color="green", label="_nolegend_")
            in_region = False
    if in_region:
        ax.axvspan(t_start, t[-1], alpha=0.15, color="green", label="_nolegend_")


def _plot_results(rec: _Record) -> None:
    t, odom_x, odom_y, fused_x, fused_y, gps_active = rec.arrays()

    error_mm = np.hypot(fused_x - odom_x, fused_y - odom_y)

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.patches as mpatches
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(14, 9))
    gs = fig.add_gridspec(2, 2, hspace=0.38, wspace=0.32)
    ax_y = fig.add_subplot(gs[0, 0])
    ax_traj = fig.add_subplot(gs[0, 1])
    ax_x = fig.add_subplot(gs[1, 0])
    ax_err = fig.add_subplot(gs[1, 1])

    fig.suptitle(
        f"Position fusion — world-Y drive  "
        f"(α={POSITION_FUSION_ALPHA}, GPS acquired {'at start' if gps_active[0] else 'mid-drive' if gps_active.any() else 'never'})",
        fontsize=12,
    )
    gps_patch = mpatches.Patch(color="green", alpha=0.3, label="GPS active")

    _shade_gps_regions(ax_y, t, gps_active)
    ax_y.plot(t, odom_y, lw=1.2, color="steelblue", label="Odometry Y")
    ax_y.plot(t, fused_y, lw=1.5, color="tomato", linestyle="--", label="Fused Y")
    ax_y.axhline(
        DRIVE_DISTANCE_MM,
        color="black",
        lw=1.0,
        linestyle=":",
        label=f"GPS-range target ({DRIVE_DISTANCE_MM:.0f} mm)",
    )
    ax_y.set_xlabel("time (s)")
    ax_y.set_ylabel("Forward progress (mm)")
    ax_y.set_title("Forward progress toward target (primary)")
    ax_y.legend(handles=[*ax_y.get_legend_handles_labels()[0], gps_patch], fontsize=8)
    ax_y.grid(True, alpha=0.3)

    # Ideal path is a straight line from the start marker to the end marker.
    x_range = max(np.abs(odom_x).max(), np.abs(fused_x).max(), 50.0)
    ax_traj.axvline(0.0, color="black", lw=1.0, linestyle=":", label="Ideal path (X=0)")
    ax_traj.plot(odom_x, odom_y, lw=1.2, color="steelblue", label="Odometry path")
    ax_traj.plot(fused_x, fused_y, lw=1.5, color="tomato", linestyle="--", label="Fused path")
    ax_traj.plot(0.0, 0.0, "go", markersize=8, label="Start marker")
    ax_traj.plot(
        0.0,
        DRIVE_DISTANCE_MM,
        "kx",
        markersize=10,
        markeredgewidth=2,
        label=f"GPS-range target ({DRIVE_DISTANCE_MM:.0f} mm)",
    )
    ax_traj.plot(odom_x[-1], odom_y[-1], "bs", markersize=7, label="End (odom)")
    ax_traj.plot(fused_x[-1], fused_y[-1], "r^", markersize=7, label="End (fused)")
    ax_traj.set_xlim(-x_range * 1.5, x_range * 1.5)
    ax_traj.set_xlabel("X (mm)  [should stay ≈ 0]")
    ax_traj.set_ylabel("Y (mm)")
    ax_traj.set_title("2D trajectory (bird's-eye)")
    ax_traj.set_aspect("equal", adjustable="datalim")
    ax_traj.legend(fontsize=7)
    ax_traj.grid(True, alpha=0.3)

    _shade_gps_regions(ax_x, t, gps_active)
    ax_x.axhline(0.0, color="black", lw=0.8, linestyle=":")
    ax_x.plot(t, odom_x, lw=1.2, color="steelblue", label="Odometry X")
    ax_x.plot(t, fused_x, lw=1.5, color="tomato", linestyle="--", label="Fused X")
    ax_x.set_xlabel("time (s)")
    ax_x.set_ylabel("Lateral drift (mm)")
    ax_x.set_title("Lateral drift (should stay ≈ 0)")
    ax_x.legend(handles=[*ax_x.get_legend_handles_labels()[0][:2], gps_patch], fontsize=8)
    ax_x.grid(True, alpha=0.3)

    _shade_gps_regions(ax_err, t, gps_active)
    ax_err.fill_between(t, error_mm, alpha=0.3, color="darkorange")
    ax_err.plot(t, error_mm, lw=1.2, color="darkorange", label="|fused − odom|")
    ax_err.set_xlabel("time (s)")
    ax_err.set_ylabel("error (mm)")
    ax_err.set_title("Fused − odometry error magnitude")
    ax_err.legend(handles=[*ax_err.get_legend_handles_labels()[0][:1], gps_patch], fontsize=8)
    ax_err.grid(True, alpha=0.3)

    fig.savefig(_PLOT_PATH, dpi=150)
    plt.close(fig)
    print(f"Plot saved to {_PLOT_PATH}")


def run(robot: Robot) -> None:
    robot.odometry.set_position_fusion_alpha(POSITION_FUSION_ALPHA)

    rec = _Record()
    _drive_straight(robot, rec)
    _plot_results(rec)
