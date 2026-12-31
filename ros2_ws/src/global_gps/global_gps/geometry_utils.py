import numpy as np


def fit_plane_svd(points: np.ndarray) -> tuple[np.ndarray, float]:
    """Fit a plane to 3D points and return its unit normal and offset."""
    centroid = np.mean(points, axis=0)
    _, _, Vt = np.linalg.svd(points - centroid)
    normal: np.ndarray = Vt[-1]
    normal /= np.linalg.norm(normal)
    d: float = float(-normal.dot(centroid))
    return normal, d


def project_point_to_plane(
    p: np.ndarray,
    normal: np.ndarray,
    d: float,
) -> np.ndarray:
    """Project a 3D point onto the plane defined by a unit normal and offset."""
    dist = normal.dot(p) + d
    return p - dist * normal


def build_world_transform(
    origin: np.ndarray,
    x_point: np.ndarray,
    y_point: np.ndarray,
    normal: np.ndarray,
) -> np.ndarray:
    """Return a 4×4 camera-to-world transform with the ground normal as world Z."""
    X = x_point - origin
    X /= np.linalg.norm(X)

    Y = y_point - origin
    Y -= X * np.dot(Y, X)          # Gram–Schmidt: remove X component
    Y /= np.linalg.norm(Y)

    Z = normal

    T_cam_from_world = np.eye(4)
    T_cam_from_world[:3, 0] = X
    T_cam_from_world[:3, 1] = Y
    T_cam_from_world[:3, 2] = Z
    T_cam_from_world[:3, 3] = origin

    return np.linalg.inv(T_cam_from_world)
