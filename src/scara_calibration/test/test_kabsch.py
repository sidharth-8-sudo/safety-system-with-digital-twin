import math
import numpy as np
from scara_calibration.kabsch import kabsch, leave_one_out, matrix_to_quat
from scara_perception.geometry import quat_to_matrix


def rot(rx, ry, rz):
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def test_recovers_transform_with_noise():
    rng = np.random.default_rng(42)
    R, t = rot(-2.1, 0.05, 1.6), np.array([2.0, 0.1, 1.8])
    p_base = np.column_stack([rng.uniform(0.2, 0.6, 12), rng.uniform(-0.5, 0.5, 12), rng.uniform(0.1, 0.35, 12)])
    p_cam = (p_base - t) @ R            # inverse: p_cam = R^T (p_base - t)
    p_cam += rng.normal(0, 0.003, p_cam.shape)        # 3 mm depth noise
    T, res = kabsch(p_cam, p_base)
    # What matters is the error where PEOPLE are, not at the camera origin. The calibration points only
    # span the robot reach (<= 0.6 m, low z); check extrapolation to the zone boundaries and body heights.
    test_base = np.array([[x, y, z] for x in (-1.0, 0.0, 1.0, 1.6) for y in (-1.6, 0.0, 1.6) for z in (0.2, 1.0, 1.7)])
    test_cam = (test_base - t) @ R
    err = np.linalg.norm(test_cam @ T[:3, :3].T + T[:3, 3] - test_base, axis=1)
    assert err.max() < 0.05, err.max()          # few cm at 1.6 m / 1.7 m height from 3 mm noise
    assert np.sqrt(np.mean(res ** 2)) < 0.006
    assert np.sqrt(np.mean(leave_one_out(p_cam, p_base) ** 2)) < 0.01


def test_quat_roundtrip():
    R = rot(0.3, -1.2, 2.5)
    assert np.allclose(quat_to_matrix(*matrix_to_quat(R)), R, atol=1e-9)


def test_collinear_rejected():
    p = np.column_stack([np.linspace(0, 1, 5), np.zeros(5), np.zeros(5)])
    try:
        kabsch(p, p)
        assert False
    except ValueError:
        pass
