"""Class-agnostic workspace intrusion from the point cloud (pure numpy).

Why: a person detector can miss people (crouching, partly occluded, unusual clothing,
lying down) and does not see objects/carts. Anything that is NOT background and NOT the
robot itself inside the monitored volume is reported as an 'object'.
"""
from collections import deque
import numpy as np

from scara_safety.kinematics import ScaraGeometry, fk_points


def crop(pts, radius, z_min, z_max):
    r = np.hypot(pts[:, 0], pts[:, 1])
    keep = (r <= radius) & (pts[:, 2] >= z_min) & (pts[:, 2] <= z_max) & np.isfinite(pts).all(axis=1)
    return pts[keep]


def self_filter(pts, q, g: ScaraGeometry, margin, z_top=None, hose_margin=0.0):
    """Remove points belonging to the robot: within `margin` of the arm capsules (horizontal) and
    below the top of the arm (z_top, default arm height + 0.15 m), plus the base column.
    hose_margin > 0 also removes a corridor along the straight line base column -> arm end: the cable
    hoses run that way, not along the bent arm, so with the elbow bent they hang 0.15-0.2 m beside the
    links (2026-10-15: false 'object' at 0.25-0.78 m height in every frame while the robot moved)."""
    if q is None or len(pts) == 0:
        return pts
    base, elbow, wrist, tool = fk_points(q, g)
    keep = np.ones(len(pts), dtype=bool)
    xy = pts[:, :2]
    if z_top is None:
        z_top = g.h_j1 + g.h_j2 + 0.15
    for a, b in ((base, elbow), (elbow, wrist)):
        ab = (b - a)[:2]
        L2 = float(ab @ ab) or 1e-9
        t = np.clip(((xy - a[:2]) @ ab) / L2, 0, 1)
        d = np.linalg.norm(xy - (a[:2] + t[:, None] * ab), axis=1)
        keep &= ~((d < margin) & (pts[:, 2] < z_top))
    # quill / tool hanging below the wrist
    d = np.linalg.norm(xy - wrist[:2], axis=1)
    keep &= ~((d < margin) & (pts[:, 2] < z_top))
    if hose_margin > 0:
        ab = (wrist - base)[:2]
        L2 = float(ab @ ab) or 1e-9
        t = np.clip(((xy - base[:2]) @ ab) / L2, 0, 1)
        d = np.linalg.norm(xy - (base[:2] + t[:, None] * ab), axis=1)
        keep &= ~((d < hose_margin) & (pts[:, 2] < z_top))
    # base column
    keep &= ~((np.hypot(pts[:, 0], pts[:, 1]) < 0.25) & (pts[:, 2] < g.h_j1 + 0.05))
    return pts[keep]


def voxel_keys(pts, voxel):
    return np.floor(pts / voxel).astype(np.int32)


class BackgroundModel:
    """Voxels occupied in >= `frac` of the learning frames are static background (table, fixtures)."""

    def __init__(self, voxel):
        self.voxel = voxel
        self.counts = {}
        self.frames = 0
        self.static = set()

    def add(self, pts):
        for k in {tuple(v) for v in voxel_keys(pts, self.voxel)}:
            self.counts[k] = self.counts.get(k, 0) + 1
        self.frames += 1

    def finalize(self, frac=0.5):
        self.static = {k for k, c in self.counts.items() if c >= frac * self.frames}
        # dilate by one voxel to absorb depth noise at background edges
        dil = set()
        for (x, y, z) in self.static:
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        dil.add((x + dx, y + dy, z + dz))
        self.static = dil
        return len(self.static)

    def save(self, path):
        np.save(path, np.array(sorted(self.static), dtype=np.int32).reshape(-1, 3))

    def load(self, path):
        self.static = {tuple(v) for v in np.load(path)}


def foreground_clusters(pts, voxel, background: set, min_points):
    """Group non-background points into 26-connected voxel clusters. Returns list of Nx3 arrays."""
    if len(pts) == 0:
        return []
    keys = voxel_keys(pts, voxel)
    buckets = {}
    for i, k in enumerate(map(tuple, keys)):
        if k in background:
            continue
        buckets.setdefault(k, []).append(i)
    seen, clusters = set(), []
    for start in buckets:
        if start in seen:
            continue
        seen.add(start)
        comp, dq = [], deque([start])
        while dq:
            k = dq.popleft()
            comp.extend(buckets[k])
            x, y, z = k
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        n = (x + dx, y + dy, z + dz)
                        if n in buckets and n not in seen:
                            seen.add(n)
                            dq.append(n)
        if len(comp) >= min_points:
            clusters.append(pts[comp])
    return clusters
