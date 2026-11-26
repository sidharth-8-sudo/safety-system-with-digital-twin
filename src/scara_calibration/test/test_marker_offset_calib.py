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


def _stereo(cam, k_true, depth_step, rng):
    """Camera that reads depth k_true too short/long and in quantised steps; the image direction stays exact."""
    rng_m = np.linalg.norm(cam, axis=1)
    measured = np.round(rng_m / k_true / depth_step + rng.uniform(-0.5, 0.5, len(cam))) * depth_step
    return cam * (measured / rng_m)[:, None]


def test_weighted_fit_recovers_depth_scale_and_pose():
    cam, xyzu, R, t = _synthetic(n=15)
    k_true = 0.976                                      # depth reads 2.4 % long (seen on the Gemini EW)
    meas = _stereo(cam, k_true, 0.03, np.random.default_rng(3))
    R2, t2, o, k, across, along = mc.fit_weighted(meas, xyzu, 0.06, solve_offset=True)
    assert abs(k - k_true) < 0.01
    assert np.abs(t2 - t).max() < 0.015
    assert np.sqrt(np.mean(across ** 2)) < 0.003         # image direction is exact here


def test_weighted_fit_beats_equal_weights_with_quantised_biased_depth():
    cam, xyzu, R, t = _synthetic(n=15)
    meas = _stereo(cam, 0.976, 0.03, np.random.default_rng(4))
    _, t_classic, _, _ = mc.fit(meas, xyzu, 0.06, solve_offset=True)
    _, t_weighted, _, _, _, _ = mc.fit_weighted(meas, xyzu, 0.06, solve_offset=True)
    assert np.linalg.norm(t_weighted - t) < np.linalg.norm(t_classic - t)


def test_u_span_is_circular():
    u = np.radians([100.7, 98.3, 147.7, 73.9, -270.0, -286.4, -295.2])
    assert abs(mc.circular_span_deg(u) - (147.7 - 64.8)) < 1e-6
