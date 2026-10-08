import math
import pytest
from scara_safety.zones import (Zone, ZoneConfig, DynamicArmZone, classify_point, point_in_polygon,
                                GREEN, YELLOW, RED, FAULT, zone_config_from_dict)
from scara_safety.kinematics import ScaraGeometry, fk_points, distance_to_arm_2d
from scara_safety.safety_logic import SafetyStateFilter, FilterParams
import yaml, os

G = ScaraGeometry()


def cfg(dynamic=False):
    return ZoneConfig(zones=[Zone('red', RED, 'cylinder', 0, 2.2, radius=1.0),
                             Zone('yellow', YELLOW, 'cylinder', 0, 2.2, radius=1.6),
                             Zone('green', GREEN, 'cylinder', 0, 2.2, radius=2.4)],
                      dynamic=DynamicArmZone(enabled=dynamic, red_margin=0.4, yellow_margin=0.9, z_min=0, z_max=2.2),
                      geometry=G)


def test_fk_reach():
    _, elbow, wrist, _ = fk_points([0, 0, 0, 0], G)
    assert math.isclose(wrist[0], 0.6, abs_tol=1e-9) and math.isclose(elbow[0], 0.325)
    _, _, wrist, _ = fk_points([math.pi / 2, 0, 0, 0], G)
    assert math.isclose(wrist[1], 0.6, abs_tol=1e-9)


@pytest.mark.parametrize('r,expected', [(3.0, GREEN), (2.0, GREEN), (1.3, YELLOW), (0.8, RED)])
def test_static_levels(r, expected):
    lvl, _, _ = classify_point(cfg(), (r, 0, 1.0), body_radius=0.0)
    assert lvl == expected


def test_body_radius_makes_it_conservative():
    # centre at 1.1 m (yellow) but body edge 0.15 m closer -> touches red
    assert classify_point(cfg(), (1.1, 0, 1.0), 0.15)[0] == RED


def test_z_range():
    assert classify_point(cfg(), (0.5, 0, 3.0), 0.0)[0] == GREEN   # above monitored volume


def test_dynamic_arm_zone():
    q = [0, 0, 0, 0]                         # arm pointing +x, wrist at 0.6
    c = cfg(dynamic=True)
    c.zones = []                             # isolate the dynamic zone
    assert classify_point(c, (0.9, 0, 1.0), 0.0, q)[0] == RED       # 0.3 m from wrist
    assert classify_point(c, (1.3, 0, 1.0), 0.0, q)[0] == YELLOW    # 0.7 m
    assert classify_point(c, (-1.3, 0, 1.0), 0.0, q)[0] == GREEN    # behind the robot, 1.3 m from base
    assert math.isclose(distance_to_arm_2d((0.3, 0.5, 0), q, G), 0.5)


def test_polygon():
    sq = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert point_in_polygon(0.5, 0.5, sq) and not point_in_polygon(1.5, 0.5, sq)
    z = Zone('bay', RED, 'polygon', 0, 2, polygon=sq)
    assert z.contains(1.05, 0.5, 1.0, inflate=0.1) and not z.contains(1.2, 0.5, 1.0, inflate=0.1)


def test_yaml_loads():
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'zones.yaml')
    c = zone_config_from_dict(yaml.safe_load(open(path)))
    assert len(c.zones) == 3 and c.dynamic.enabled and math.isclose(c.geometry.reach, 0.6)


def test_filter_sequence():
    f = SafetyStateFilter(FilterParams(release_time_s=1.0))
    assert f.update(0.0, True, GREEN, GREEN) == FAULT          # starts in FAULT
    assert f.update(1.1, True, GREEN, GREEN) == GREEN          # healthy for 1 s -> released
    assert f.update(1.2, True, RED, RED) == RED                # immediate escalation
    assert f.update(1.3, True, YELLOW, RED) == RED             # inside hysteresis band -> hold
    assert f.update(1.4, True, YELLOW, YELLOW) == RED          # release timer starts
    assert f.update(2.3, True, YELLOW, YELLOW) == RED          # 0.9 s
    assert f.update(2.45, True, YELLOW, YELLOW) == YELLOW      # 1.05 s -> step down
    assert f.update(2.5, True, RED, RED) == RED                # re-entry is immediate again
    assert f.update(2.6, False, GREEN, GREEN) == FAULT         # health fault dominates everything
    assert f.update(2.7, True, GREEN, GREEN) == FAULT
    assert f.update(3.8, True, GREEN, GREEN) == GREEN


def test_flicker_does_not_release():
    f = SafetyStateFilter(FilterParams(release_time_s=1.0))
    f.update(0, True, GREEN, GREEN); f.update(1.5, True, GREEN, GREEN)
    f.update(2.0, True, YELLOW, YELLOW)
    t = 2.0
    for k in range(30):                      # detection flickers every 100 ms
        t += 0.1
        lvl = YELLOW if k % 2 else GREEN
        assert f.update(t, True, lvl, lvl) == YELLOW
