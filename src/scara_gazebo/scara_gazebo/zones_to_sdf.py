"""Generate a visual-only SDF model of the safety zones from zones.yaml (single source of truth)."""
import sys
import yaml

RGBA = {'GREEN': '0.1 0.8 0.2 0.25', 'YELLOW': '1.0 0.85 0.0 0.25', 'RED': '0.9 0.1 0.1 0.30'}


def zones_sdf(zones_yaml_path: str) -> str:
    with open(zones_yaml_path) as f:
        cfg = yaml.safe_load(f)
    visuals = []
    order = {'GREEN': 0, 'YELLOW': 1, 'RED': 2}
    for i, z in enumerate(sorted(cfg.get('zones', []), key=lambda z: order[z['level'].upper()])):
        lvl = z['level'].upper()
        h = 0.004 + 0.002 * order[lvl]        # stacked thin discs, no z-fighting
        mat = f"<material><ambient>{RGBA[lvl]}</ambient><diffuse>{RGBA[lvl]}</diffuse></material>"
        if z['type'] == 'cylinder':
            cx, cy = z.get('center', [0, 0])
            visuals.append(f"<visual name='z{i}_{z['name']}'><pose>{cx} {cy} {h} 0 0 0</pose>"
                           f"<geometry><cylinder><radius>{z['radius']}</radius><length>0.002</length></cylinder>"
                           f"</geometry>{mat}<cast_shadows>false</cast_shadows></visual>")
        elif z['type'] == 'polygon':
            pts = ''.join(f'<point>{x} {y}</point>' for x, y in z['points'])
            visuals.append(f"<visual name='z{i}_{z['name']}'><pose>0 0 {h} 0 0 0</pose>"
                           f"<geometry><polyline>{pts}<height>0.002</height></polyline></geometry>{mat}</visual>")
        elif z['type'] == 'box':
            (x0, y0), (x1, y1) = z['min'], z['max']
            visuals.append(f"<visual name='z{i}_{z['name']}'><pose>{(x0+x1)/2} {(y0+y1)/2} {h} 0 0 0</pose>"
                           f"<geometry><box><size>{x1-x0} {y1-y0} 0.002</size></box></geometry>{mat}</visual>")
    # NB: no <collision> elements -> zones never interact with physics or the camera's depth
    return ("<?xml version='1.0'?><sdf version='1.9'><model name='safety_zones'><static>true</static>"
            "<link name='zones'>" + ''.join(visuals) + "</link></model></sdf>")


def main():
    print(zones_sdf(sys.argv[1]))


if __name__ == '__main__':
    main()
