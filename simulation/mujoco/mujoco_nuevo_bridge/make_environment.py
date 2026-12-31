import math
from make_robot import MM_TO_M, MODELS_DIR
import mujoco

output_xml = "env_empty.xml"
OUTPUT_XML = MODELS_DIR / output_xml

HALF_OBSTACLE_HEIGHT = 200.0 * MM_TO_M
HALF_WALL_HEIGHT = 200.0 * MM_TO_M
HALF_WALL_THICKNESS = 4.0 * MM_TO_M

OBSTACLE_RGBA = [1.0, 0.475, 0.0, 1.0]
WALL_RGBA = [0.7, 0.7, 0.7, 1.0]

Point2D = tuple[float, float]
WallSegment = tuple[Point2D, Point2D]
CylinderObstacle = tuple[float, float, float]

# Obstacle list specified as tuples of (x, y, radius) in mm
OBSTACLES_MM: list[CylinderObstacle] = [
    # (-400.0, 500.0, 100.0),
    # (400.0, 1500.0, 100.0),
    # (-400.0, 2500.0, 100.0),
]

# Wall list specified as tuples of (x, y) endpoint tuples in mm
WALLS_MM: list[WallSegment] = [
    # ((-1000.0, 0.0), (-1000.0, 3000.0)),
    # ((1000.0, 0.0), (1000.0, 3000.0)),
]


def main() -> None:
    spec = mujoco.MjSpec()
    spec.modelname = OUTPUT_XML.stem
    spec.compiler.degree = False
    spec.option.timestep = 0.01

    # Override light and floor from robot.xml
    spec.worldbody.add_geom(
        name="floor",
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[3.0, 3.0, 0.5],
        rgba=[0.25, 0.3, 0.35, 1.0],
    )
    spec.worldbody.add_light(pos=[0.0, 0.0, 3.0], castshadow=False)

    # Generate obstacles
    for i, (x_mm, y_mm, r_mm) in enumerate(OBSTACLES_MM):
        if r_mm <= 0.0:
            raise ValueError(f"obstacle_{i} radius must be positive, got {r_mm} mm")
        spec.worldbody.add_geom(
            name=f"obstacle_{i}",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            pos=[x_mm * MM_TO_M, y_mm * MM_TO_M, HALF_OBSTACLE_HEIGHT],
            size=[r_mm * MM_TO_M, HALF_OBSTACLE_HEIGHT, 0.0],
            rgba=OBSTACLE_RGBA,
        )

    # Generate walls
    for i, ((x1_mm, y1_mm), (x2_mm, y2_mm)) in enumerate(WALLS_MM):
        x1, y1 = x1_mm * MM_TO_M, y1_mm * MM_TO_M
        x2, y2 = x2_mm * MM_TO_M, y2_mm * MM_TO_M
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if length == 0.0:
            raise ValueError(
                f"wall_{i} has zero length: ({x1_mm}, {y1_mm}) -> ({x2_mm}, {y2_mm})"
            )

        yaw = math.atan2(dy, dx)
        half_yaw = 0.5 * yaw
        spec.worldbody.add_geom(
            name=f"wall_{i}",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[0.5 * (x1 + x2), 0.5 * (y1 + y2), HALF_WALL_HEIGHT],
            quat=[math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)],
            size=[0.5 * length, HALF_WALL_THICKNESS, HALF_WALL_HEIGHT],
            rgba=WALL_RGBA,
        )

    spec.compile()
    OUTPUT_XML.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT_XML.write_text(spec.to_xml(), encoding="utf-8")


if __name__ == "__main__":
    main()
