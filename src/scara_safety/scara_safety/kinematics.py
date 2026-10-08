"""SCARA forward kinematics used for dynamic (arm-following) zones and calibration.

Pure Python / numpy - no ROS imports, so it can be unit-tested anywhere.
Joint vector convention (same as /joint_states and the URDF):
    q = [J1 rad, J2 rad, J3 m (<=0 is down), J4 rad]
"""
from dataclasses import dataclass
import math
import numpy as np


@dataclass
class ScaraGeometry:
    L1: float = 0.325          # T6-602S CAD (scara_description)
    L2: float = 0.275
    h_j1: float = 0.2095
    h_j2: float = 0.065
    shaft_len: float = 0.189   # derived so tool0 matches the CAD, see fk_points

    @property
    def reach(self) -> float:
        return self.L1 + self.L2


def fk_points(q, g: ScaraGeometry):
    """Return 3D points [base_axis, elbow, wrist(J3 axis), tool0] in base_link."""
    t1, t2, d3, t4 = q
    elbow = np.array([g.L1 * math.cos(t1), g.L1 * math.sin(t1), g.h_j1])
    wrist = elbow + np.array([g.L2 * math.cos(t1 + t2), g.L2 * math.sin(t1 + t2), g.h_j2])
    tool = wrist + np.array([0.0, 0.0, d3 - g.shaft_len + 0.10 - 0.005])
    base = np.array([0.0, 0.0, g.h_j1])
    return base, elbow, wrist, tool


def tool_pose(q, g: ScaraGeometry, tool_offset=(0.0, 0.0, 0.0)):
    """tool0 position + yaw, plus an optional offset expressed in the tool frame."""
    _, _, _, tool = fk_points(q, g)
    yaw = q[0] + q[1] + q[3]
    c, s = math.cos(yaw), math.sin(yaw)
    ox, oy, oz = tool_offset
    return tool + np.array([c * ox - s * oy, s * ox + c * oy, oz]), yaw


def point_segment_distance_2d(p, a, b) -> float:
    """Horizontal (XY) distance from point p to segment ab."""
    p, a, b = (np.asarray(v, dtype=float)[:2] for v in (p, a, b))
    ab = b - a
    denom = float(ab @ ab)
    t = 0.0 if denom < 1e-12 else float(np.clip((p - a) @ ab / denom, 0.0, 1.0))
    return float(np.linalg.norm(p - (a + t * ab)))


def distance_to_arm_2d(p, q, g: ScaraGeometry) -> float:
    """Horizontal distance from p to the arm (two capsules base->elbow->wrist)."""
    base, elbow, wrist, _ = fk_points(q, g)
    return min(point_segment_distance_2d(p, base, elbow),
               point_segment_distance_2d(p, elbow, wrist))
