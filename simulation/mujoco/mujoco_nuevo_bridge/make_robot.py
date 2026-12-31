import math
from pathlib import Path

import mujoco
import robot.hardware_map as hm

output_xml = "robot.xml"
MODELS_DIR = Path(__file__).resolve().parent / "models"
OUTPUT_XML = MODELS_DIR / output_xml

MM_TO_M = 1e-3

BODY_HALF_LENGTH = 0.288 / 2.0
BODY_HALF_WIDTH = 0.288 / 2.0
BODY_HALF_HEIGHT = 0.0254
BODY_RGBA = [0.5, 0.5, 0.5, 1.0]

WHEEL_DIAMETER = hm.WHEEL_DIAMETER * MM_TO_M
WHEEL_RADIUS = 0.5 * WHEEL_DIAMETER
WHEEL_HALF_BASE = (hm.WHEEL_BASE / 2.0) * MM_TO_M
WHEEL_HALF_WIDTH = 0.0254 / 2.0
WHEEL_RGBA = [0.15, 0.15, 0.15, 1.0]
# Rotate cylinder local +Z axis by +pi/2 around X so wheel axle aligns with Y.
WHEEL_QUAT = [math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0]

LIDAR_BODY_POS = [
    hm.LIDAR_MOUNT_X_MM * MM_TO_M,
    hm.LIDAR_MOUNT_Y_MM * MM_TO_M,
    WHEEL_DIAMETER + BODY_HALF_HEIGHT,
]
LIDAR_HALF_LENGTH = 0.0556 / 2.0
LIDAR_BASE_HEIGHT = 0.021
LIDAR_HALF_BASE_HEIGHT = LIDAR_BASE_HEIGHT / 2.0
LIDAR_HALF_TOP_HEIGHT = 0.0203 / 2.0
LIDAR_NRAYS = 360
LIDAR_STEP_ANG = (2.0 * math.pi) / LIDAR_NRAYS
LIDAR_RGBA = [0.1, 0.1, 0.1, 1.0]
LIDAR_SITE_RGBA = [1.0, 0.0, 0.0, 0.2]


def main() -> None:
    spec = mujoco.MjSpec()
    spec.modelname = OUTPUT_XML.stem
    spec.compiler.degree = False
    spec.option.timestep = 0.01

    # Default floor and lighting (overridden when paired with an environment XML)
    spec.worldbody.add_geom(
        name="floor",
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[3.0, 3.0, 0.5],
        rgba=[0.25, 0.3, 0.35, 1.0],
    )
    spec.worldbody.add_light(pos=[0.0, 0.0, 3.0], castshadow=False)

    # Robot base body at wheel axle height so wheels rest on z = 0
    base_link = spec.worldbody.add_body(
        name="base_link",
        pos=[0.0, 0.0, WHEEL_RADIUS],
    )
    base_link.add_joint(name="base_free", type=mujoco.mjtJoint.mjJNT_FREE)
    base_link.add_geom(
        name="chassis",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[BODY_HALF_LENGTH, 0.0, WHEEL_DIAMETER],
        size=[BODY_HALF_LENGTH, BODY_HALF_WIDTH, BODY_HALF_HEIGHT],
        rgba=BODY_RGBA,
    )

    # Left and right driven wheels
    base_link.add_geom(
        name="left_wheel_geom",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.0, WHEEL_HALF_BASE, 0.0],
        quat=WHEEL_QUAT,
        size=[WHEEL_RADIUS, WHEEL_HALF_WIDTH, 0.0],
        rgba=WHEEL_RGBA,
    )
    base_link.add_geom(
        name="right_wheel_geom",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.0, -WHEEL_HALF_BASE, 0.0],
        quat=WHEEL_QUAT,
        size=[WHEEL_RADIUS, WHEEL_HALF_WIDTH, 0.0],
        rgba=WHEEL_RGBA,
    )

    # Left and right free omni wheels
    base_link.add_geom(
        name="left_omni_geom",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        pos=[2.0 * BODY_HALF_LENGTH, WHEEL_HALF_BASE, 0.0],
        size=[WHEEL_RADIUS, 0.0, 0.0],
        rgba=WHEEL_RGBA,
    )
    base_link.add_geom(
        name="right_omni_geom",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        pos=[2.0 * BODY_HALF_LENGTH, -WHEEL_HALF_BASE, 0.0],
        size=[WHEEL_RADIUS, 0.0, 0.0],
        rgba=WHEEL_RGBA,
    )

    # IMU site & velocity sensors
    base_link.add_site(name="imu_site", pos=[0.0, 0.0, 0.0])
    spec.add_sensor(
        name="body_lin_vel",
        type=mujoco.mjtSensor.mjSENS_VELOCIMETER,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
        objname="imu_site",
    )
    spec.add_sensor(
        name="body_ang_vel",
        type=mujoco.mjtSensor.mjSENS_GYRO,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
        objname="imu_site",
    )

    # LiDAR body, housing geoms, scan sites, and rangefinder sensors
    lidar_body = base_link.add_body(
        name="lidar_body",
        pos=LIDAR_BODY_POS,
    )
    lidar_body.add_geom(
        name="lidar_housing_top",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=[0.0, 0.0, LIDAR_BASE_HEIGHT + LIDAR_HALF_TOP_HEIGHT],
        size=[LIDAR_HALF_LENGTH, LIDAR_HALF_TOP_HEIGHT, 0.0],
        rgba=LIDAR_RGBA,
    )
    lidar_body.add_geom(
        name="lidar_housing_base",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, 0.0, LIDAR_HALF_BASE_HEIGHT],
        size=[LIDAR_HALF_LENGTH, LIDAR_HALF_LENGTH, LIDAR_HALF_BASE_HEIGHT],
        rgba=LIDAR_RGBA,
    )

    inv_sqrt2 = math.sqrt(0.5)
    for i in range(LIDAR_NRAYS):
        half_ang = 0.5 * i * LIDAR_STEP_ANG
        ca = math.cos(half_ang)
        sa = math.sin(half_ang)
        site_name = f"lidar_site_{i:03d}"
        # Orient local +Z along (cos(ang), sin(ang), 0) in lidar_body frame.
        lidar_body.add_site(
            name=site_name,
            pos=[0.0, 0.0, LIDAR_BASE_HEIGHT],
            quat=[inv_sqrt2 * ca, -inv_sqrt2 * sa, inv_sqrt2 * ca, inv_sqrt2 * sa],
            size=[0.0002, 0.0, 0.0],
            rgba=LIDAR_SITE_RGBA,
        )
        rf = spec.add_sensor(
            name=f"lidar_rangefinder_{i:03d}",
            type=mujoco.mjtSensor.mjSENS_RANGEFINDER,
            objtype=mujoco.mjtObj.mjOBJ_SITE,
            objname=site_name,
        )
        # MjSpec leaves rangefinder intprm[0] (data bitmask) at 0; 1 = scalar distance.
        rf.intprm[0] = 1

    spec.compile()
    OUTPUT_XML.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT_XML.write_text(spec.to_xml(), encoding="utf-8")


if __name__ == "__main__":
    main()
