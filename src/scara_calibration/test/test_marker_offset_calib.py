import math
import numpy as np
from scara_calibration import marker_offset_calib as mc


def _synthetic(n=12, offset=(0.03, -0.045), drop=0.06, noise=0.0, u_span=90, seed=1):
    rng = np.random.default_rng(seed)
    ang = np.radians([25, -40, 120])
    cx, sx = math.cos(ang[0]), math.sin(ang[0])
    cy, sy = math.cos(ang[1]), math.sin(ang[1])
    cz, sz = math.cos(ang[2]), math.sin(ang[2])
    R = (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
         @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))
    t = np.array([0.2, -0.1, 1.3])
    xyzu = np.column_stack([rng.uniform(-0.3, 0.4, n), rng.uniform(0.2, 0.5, n), rng.uniform(-0.15, 0, n),
                            np.radians(rng.uniform(-u_span / 2, u_span / 2, n))])
    cam = mc.base_points(xyzu, np.array(offset), drop) @ R.T + t + rng.normal(0, noise, (n, 3))
    return cam, xyzu, R, t


def test_recovers_pose_and_horizontal_offset():
    cam, xyzu, R, t = _synthetic()
    R2, t2, o, res = mc.fit(cam, xyzu, 0.06, solve_offset=True)
    assert np.allclose(o, [0.03, -0.045], atol=1e-6)
    assert np.allclose(R2, R, atol=1e-6) and np.allclose(t2, t, atol=1e-6)
    assert res.max() < 1e-6


def test_noise_gives_mm_level_result():
    cam, xyzu, R, t = _synthetic(noise=0.003)          # 3 mm depth/marker noise
    _, t2, o, res = mc.fit(cam, xyzu, 0.06, solve_offset=True)
    assert np.abs(o - [0.03, -0.045]).max() < 0.006
    assert np.sqrt(np.mean(res ** 2)) < 0.006


def test_without_u_variation_offset_is_not_used():
    cam, xyzu, R, t = _synthetic(u_span=0)
    _, _, o, res = mc.fit(cam, xyzu, 0.06, solve_offset=False)
    assert np.allclose(o, 0)
    assert res.max() < 1e-6        # constant offset absorbed into the camera translation


def test_quaternion_roundtrip():
    cam, xyzu, R, t = _synthetic()
    x, y, z, w = mc.rot_to_quat(R)
    Rq = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                   [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                   [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    assert np.allclose(Rq, R, atol=1e-9)
