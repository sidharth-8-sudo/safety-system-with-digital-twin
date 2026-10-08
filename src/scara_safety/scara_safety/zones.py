"""Safety-zone geometry, evaluated in the robot frame (base_link). Pure Python.

Three zone kinds are supported and can be mixed:
  * cylinder : annulus around the robot J1 axis       -> r = sqrt(x^2+y^2) <= radius
  * polygon  : vertical prism over an XY polygon       -> point-in-polygon (ray casting)
  * box      : axis-aligned box                        -> bounds check
plus an optional *dynamic arm zone*: distance from the person to the current arm
capsules (from forward kinematics) compared to red/yellow margins.

Every zone also has a z-range so that e.g. objects on the table below a height are ignored.
A person is represented by the body point closest to the robot plus a body radius:
the person "occupies" a zone if any part of that disc intersects the zone.
"""
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple
import math

from .kinematics import ScaraGeometry, distance_to_arm_2d

FAULT, GREEN, YELLOW, RED = 0, 1, 2, 3
LEVEL_NAMES = {FAULT: 'FAULT', GREEN: 'GREEN', YELLOW: 'YELLOW', RED: 'RED'}


@dataclass
class Zone:
    name: str
    level: int                    # GREEN / YELLOW / RED
    kind: str                     # cylinder | polygon | box
    z_min: float = -0.5
    z_max: float = 2.5
    radius: float = 0.0           # cylinder
    center: Tuple[float, float] = (0.0, 0.0)
    polygon: List[Tuple[float, float]] = field(default_factory=list)
    box_min: Tuple[float, float] = (0.0, 0.0)
    box_max: Tuple[float, float] = (0.0, 0.0)

    def contains(self, x: float, y: float, z: float, inflate: float = 0.0) -> bool:
        """True if the disc of radius `inflate` around (x, y) touches the zone (and z in range)."""
        if not (self.z_min <= z <= self.z_max):
            return False
        if self.kind == 'cylinder':
            return math.hypot(x - self.center[0], y - self.center[1]) <= self.radius + inflate
        if self.kind == 'box':
            dx = max(self.box_min[0] - x, 0.0, x - self.box_max[0])
            dy = max(self.box_min[1] - y, 0.0, y - self.box_max[1])
            return math.hypot(dx, dy) <= inflate
        if self.kind == 'polygon':
            if point_in_polygon(x, y, self.polygon):
                return True
            return inflate > 0 and distance_to_polygon_edges(x, y, self.polygon) <= inflate
        raise ValueError(f'unknown zone kind {self.kind}')


def point_in_polygon(x: float, y: float, poly: Sequence[Tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y):
            x_cross = xi + (y - yi) * (xj - xi) / (yj - yi)
            if x < x_cross:
                inside = not inside
        j = i
    return inside


def distance_to_polygon_edges(x, y, poly) -> float:
    best = float('inf')
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        abx, aby = bx - ax, by - ay
        L2 = abx * abx + aby * aby
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * abx + (y - ay) * aby) / L2))
        best = min(best, math.hypot(x - (ax + t * abx), y - (ay + t * aby)))
    return best


@dataclass
class DynamicArmZone:
    enabled: bool = False
    red_margin: float = 0.5        # person within this horizontal distance of the arm -> RED
    yellow_margin: float = 1.0
    z_min: float = -0.5
    z_max: float = 2.5


@dataclass
class ZoneConfig:
    zones: List[Zone]
    dynamic: DynamicArmZone
    geometry: ScaraGeometry


def zone_config_from_dict(d: dict) -> ZoneConfig:
    zones = []
    for z in d.get('zones', []):
        zones.append(Zone(
            name=z['name'], level={'GREEN': GREEN, 'YELLOW': YELLOW, 'RED': RED}[z['level'].upper()],
            kind=z['type'], z_min=float(z.get('z_min', -0.5)), z_max=float(z.get('z_max', 2.5)),
            radius=float(z.get('radius', 0.0)), center=tuple(z.get('center', (0.0, 0.0))),
            polygon=[tuple(p) for p in z.get('points', [])],
            box_min=tuple(z.get('min', (0.0, 0.0))), box_max=tuple(z.get('max', (0.0, 0.0)))))
    dz = d.get('dynamic_arm_zone', {}) or {}
    dyn = DynamicArmZone(enabled=bool(dz.get('enabled', False)),
                         red_margin=float(dz.get('red_margin', 0.5)),
                         yellow_margin=float(dz.get('yellow_margin', 1.0)),
                         z_min=float(dz.get('z_min', -0.5)), z_max=float(dz.get('z_max', 2.5)))
    g = d.get('robot_geometry', {}) or {}
    geom = ScaraGeometry(**{k: float(v) for k, v in g.items()})
    return ZoneConfig(zones=zones, dynamic=dyn, geometry=geom)


def classify_point(cfg: ZoneConfig, p, body_radius: float, q: Optional[Sequence[float]] = None,
                   inflate: float = 0.0):
    """Return (level, zone_name, arm_distance) for one person/object point in base_link.

    level is the MOST RESTRICTIVE level of all zones the body touches (GREEN if none).
    `inflate` adds hysteresis distance (used when deciding whether to release a state).
    """
    x, y, z = p
    level, name = GREEN, ''
    for zn in cfg.zones:
        if zn.level > level and zn.contains(x, y, z, inflate=body_radius + inflate):
            level, name = zn.level, zn.name
    arm_dist = -1.0
    if q is not None:
        arm_dist = max(0.0, distance_to_arm_2d(p, q, cfg.geometry) - body_radius)
        d = cfg.dynamic
        if d.enabled and d.z_min <= z <= d.z_max:
            if arm_dist <= d.red_margin + inflate and RED > level:
                level, name = RED, 'dynamic_arm_red'
            elif arm_dist <= d.yellow_margin + inflate and YELLOW > level:
                level, name = YELLOW, 'dynamic_arm_yellow'
    return level, name, arm_dist
