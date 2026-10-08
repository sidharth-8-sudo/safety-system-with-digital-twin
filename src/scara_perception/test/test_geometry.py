import numpy as np
from scara_perception.geometry import deproject, person_statistics, quat_to_matrix, depth_to_meters
from scara_perception.intrusion import BackgroundModel, foreground_clusters, self_filter, crop
from scara_safety.kinematics import ScaraGeometry


def test_deproject_center_and_offset():
    K = [500, 0, 320, 0, 500, 200, 0, 0, 1]
    p = deproject(np.array([320, 820]), np.array([200, 200]), np.array([2.0, 2.0], np.float32), K)
    assert np.allclose(p[0], [0, 0, 2]) and np.allclose(p[1], [2, 0, 2])


def test_depth_units():
    assert np.isclose(depth_to_meters(np.array([[1500]], np.uint16), '16UC1')[0, 0], 1.5)
    assert depth_to_meters(np.array([[np.nan]], np.float32), '32FC1')[0, 0] == 0


def test_quat_identity_and_yaw():
    assert np.allclose(quat_to_matrix(0, 0, 0, 1), np.eye(3))
    R = quat_to_matrix(0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4))
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0])


def test_person_statistics_closest_point():
    rng = np.random.default_rng(0)
    body = np.column_stack([rng.normal(1.5, 0.1, 2000), rng.normal(0, 0.1, 2000), rng.uniform(0.1, 1.8, 2000)])
    c, closest, r = person_statistics(body)
    assert abs(c[0] - 1.5) < 0.02
    assert closest[0] < 1.4 and 0.1 <= r <= 0.5


def test_intrusion_background_and_self_filter():
    rng = np.random.default_rng(1)
    table = np.column_stack([rng.uniform(0.8, 1.2, 3000), rng.uniform(-0.3, 0.3, 3000), np.full(3000, 0.75)])
    bg = BackgroundModel(0.08)
    for _ in range(5):
        bg.add(table)
    bg.finalize()
    person = np.column_stack([rng.normal(1.6, 0.08, 800), rng.normal(0.8, 0.08, 800), rng.uniform(0.2, 1.7, 800)])
    cl = foreground_clusters(np.vstack([table, person]), 0.08, bg.static, 40)
    assert len(cl) == 1 and abs(np.median(cl[0][:, 0]) - 1.6) < 0.05
    # robot arm points are removed
    arm = np.column_stack([np.linspace(0.05, 0.6, 200), np.zeros(200), np.full(200, 0.33)])
    kept = self_filter(arm, [0, 0, 0, 0], ScaraGeometry(), 0.12)
    assert len(kept) == 0
    assert len(crop(np.array([[3.0, 0, 1.0], [1.0, 0, 1.0]]), 2.4, 0.1, 2.2)) == 1
