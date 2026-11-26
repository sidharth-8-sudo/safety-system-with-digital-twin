import math
import numpy as np
from scara_calibration import auto_calib as ac
from scara_calibration import marker_offset_calib as mc
from test_marker_offset_calib import _synthetic, _stereo


def test_still_and_moving():
    p = [0.3, 0.1, -0.05, 1.0]
    assert ac.is_still([p] * 10)
    assert not ac.is_still([p] * 3)                       # too few samples
    moving = [[0.3 + i * 0.001, 0.1, -0.05, 1.0] for i in range(10)]
    assert not ac.is_still(moving)
    turning = [[0.3, 0.1, -0.05, 1.0 + i * 0.002] for i in range(10)]
    assert not ac.is_still(turning)


def test_new_pose_by_position_or_tool_angle():
    stored = [[0.3, 0.1, -0.05, math.radians(90)]]
    assert not ac.is_new_pose([0.31, 0.1, -0.05, math.radians(95)], stored)     # 10 mm, 5 deg
    assert ac.is_new_pose([0.36, 0.1, -0.05, math.radians(90)], stored)         # 60 mm away
    assert ac.is_new_pose([0.3, 0.1, -0.05, math.radians(120)], stored)         # turned 30 deg
    assert not ac.is_new_pose([0.3, 0.1, -0.05, math.radians(-270)], stored)    # -270 deg = 90 deg


def test_outlier_is_dropped_and_good_poses_kept():
    cam, xyzu, R, t = _synthetic(n=16)
    meas = _stereo(cam, 0.98, 0.03, np.random.default_rng(5))
    bad = meas.copy()
    bad[4] *= 1.06                                         # ~10 cm depth error on one pose
    keep, dropped = ac.drop_outliers(bad, xyzu, 0.06)
    assert dropped == [4]
    keep, dropped = ac.drop_outliers(meas, xyzu, 0.06)
    assert dropped == []


def _result(**kw):
    r = {'loo_across_mm': 4.9, 'loo_depth_mm': 18.4, 'num_points': 18, 'depth_scale': 0.982,
         'offset_solved': True, 'depth_scale_solved': True}
    r.update(kw)
    return r


def test_verdict():
    assert ac.verdict(_result())[0] == 'GOOD'                         # 2026-10-16 calibration
    assert ac.verdict(_result(loo_depth_mm=25))[0] == 'OK'
    assert ac.verdict(_result(num_points=10))[0] == 'OK'
    assert ac.verdict(_result(loo_across_mm=14))[0] == 'REDO'
    assert ac.verdict(_result(num_points=6))[0] == 'REDO'
    assert ac.verdict(_result(depth_scale=0.90))[0] == 'REDO'
    assert ac.verdict(_result(offset_solved=False))[0] == 'REDO'


def test_depth_scale_written_to_perception_yaml():
    text = ('person_detector:\n  ros__parameters:\n'
            '    depth_scale: 0.982           # camera depth reads 1.9 % long: from calibration 2026-10-16 01:40 '
            '(depth_scale in\n'
            'depth_intrusion:\n  ros__parameters:\n'
            '    depth_scale: 0.982           # same as person_detector (see above)\n')
    new, n = ac.update_depth_scale_text(text, 0.9761, '2026-11-24 15:00')
    assert n == 2
    assert new.count('depth_scale: 0.976 ') == 2
    assert 'camera depth reads 2.4 % long: from calibration 2026-11-24 15:00' in new
    assert '# same as person_detector' in new


def test_compute_matches_fit_weighted():
    cam, xyzu, R, t = _synthetic(n=12)
    result, info = mc.compute(cam, xyzu, 0.06)
    assert result['num_points'] == 12 and result['loo_across_mm'] < 1e-3
