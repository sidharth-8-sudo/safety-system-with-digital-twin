"""Rigid registration (Kabsch / Umeyama without scale) and helpers. Pure numpy.

Given N >= 3 non-collinear point pairs  p_base[i] = R * p_cam[i] + t,  find R, t minimising
sum ||R p_cam + t - p_base||^2:
    1. centre both sets:  P = p_cam - mean(p_cam),  Q = p_base - mean(p_base)
    2. H = P^T Q,  SVD: H = U S V^T
    3. R = V diag(1, 1, det(V U^T)) U^T      (reflection guard)
    4. t = mean(p_base) - R mean(p_cam)
Why not AX=XB hand-eye: a SCARA tool can only rotate about the vertical axis, so the
rotation part of classical hand-eye calibration is degenerate (needs >= 2 non-parallel
rotation axes). Point registration does not have that problem.
"""
import math
import numpy as np


def kabsch(p_cam: np.ndarray, p_base: np.ndarray):
    p_cam, p_base = np.asarray(p_cam, float), np.asarray(p_base, float)
    if p_cam.shape != p_base.shape or p_cam.shape[0] < 3:
        raise ValueError('need >= 3 corresponding points')
    mc, mb = p_cam.mean(0), p_base.mean(0)
    H = (p_cam - mc).T @ (p_base - mb)
    U, S, Vt = np.linalg.svd(H)
    if S[1] < 1e-6 * max(S[0], 1e-12):
        raise ValueError('points are (nearly) collinear - spread the calibration poses')
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    t = mb - R @ mc
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    res = np.linalg.norm((p_cam @ R.T + t) - p_base, axis=1)
    return T, res


def leave_one_out(p_cam, p_base):
    """Cross-validation error: honest estimate of accuracy on points NOT used for fitting."""
    p_cam, p_base = np.asarray(p_cam, float), np.asarray(p_base, float)
    errs = []
    for i in range(len(p_cam)):
        m = np.ones(len(p_cam), bool)
        m[i] = False
        T, _ = kabsch(p_cam[m], p_base[m])
        errs.append(float(np.linalg.norm(T[:3, :3] @ p_cam[i] + T[:3, 3] - p_base[i])))
    return np.array(errs)


def matrix_to_quat(R):
    """Rotation matrix -> (x, y, z, w)."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    return x / n, y / n, z / n, w / n
