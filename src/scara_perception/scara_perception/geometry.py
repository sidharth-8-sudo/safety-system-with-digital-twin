"""Pure numpy helpers: pinhole deprojection, transforms, robust person point statistics."""
import math
import numpy as np


def depth_to_meters(depth: np.ndarray, encoding: str, scale: float = 1.0) -> np.ndarray:
    """Orbbec publishes 16UC1 in millimetres; Gazebo publishes 32FC1 in metres.
    scale corrects the camera's depth scale error (depth_scale from the calibration, 0.977 = reads 2.3 % long)."""
    if encoding in ('16UC1', 'mono16'):
        return depth.astype(np.float32) * np.float32(0.001 * scale)
    if encoding == '32FC1':
        d = depth.astype(np.float32) * np.float32(scale)
        d[~np.isfinite(d)] = 0.0
        return d
    raise ValueError(f'unsupported depth encoding {encoding}')


def deproject(us: np.ndarray, vs: np.ndarray, z: np.ndarray, K) -> np.ndarray:
    """Pixels (u, v) with depth z [m] -> Nx3 points in the camera OPTICAL frame.
    X = (u - cx) * Z / fx,  Y = (v - cy) * Z / fy,  Z = Z   (REP-103 optical: x right, y down, z forward)"""
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    x = (us.astype(np.float32) - cx) * z / fx
    y = (vs.astype(np.float32) - cy) * z / fy
    return np.stack([x, y, z], axis=1)


def quat_to_matrix(x, y, z, w) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform_to_matrix(tf) -> np.ndarray:
    """geometry_msgs/Transform -> 4x4 homogeneous matrix."""
    T = np.eye(4)
    q = tf.rotation
    T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
    T[:3, 3] = [tf.translation.x, tf.translation.y, tf.translation.z]
    return T


def apply_T(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    return pts @ T[:3, :3].T + T[:3, 3]


def person_statistics(pts_base: np.ndarray, closest_percentile: float = 5.0):
    """Given a person's 3D points in base_link return (centroid, closest_point, horizontal_radius).

    closest_point: the point at the `closest_percentile` of horizontal distance to the robot J1 axis
    (a low percentile instead of the minimum rejects flying pixels at depth edges).
    """
    centroid = np.median(pts_base, axis=0)
    r_axis = np.hypot(pts_base[:, 0], pts_base[:, 1])
    k = int(np.clip(round(len(r_axis) * closest_percentile / 100.0), 0, len(r_axis) - 1))
    idx = np.argpartition(r_axis, k)[k]
    closest = pts_base[idx]
    spread = np.hypot(pts_base[:, 0] - centroid[0], pts_base[:, 1] - centroid[1])
    radius = float(np.clip(np.percentile(spread, 80), 0.10, 0.50))
    return centroid, closest, radius


def mask_pixels(mask: np.ndarray, stride: int):
    """Subsampled (u, v) pixel coordinates where mask is true."""
    vs, us = np.nonzero(mask[::stride, ::stride])
    return us * stride, vs * stride


def bbox_core_mask(shape, box, shrink: float = 0.2) -> np.ndarray:
    """Fallback when no segmentation mask: central part of the bounding box (avoids background)."""
    h, w = shape
    x1, y1, x2, y2 = box
    dx, dy = (x2 - x1) * shrink, (y2 - y1) * shrink * 0.5
    m = np.zeros((h, w), dtype=bool)
    m[int(max(0, y1 + dy)):int(min(h, y2 - dy)), int(max(0, x1 + dx)):int(min(w, x2 - dx))] = True
    return m
