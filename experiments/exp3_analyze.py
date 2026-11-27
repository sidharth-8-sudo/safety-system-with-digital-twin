#!/usr/bin/env python3
"""Experiment 3 (approach speed): measured walking speed, zone switching and safety margin per trial.

Usage: python3 exp3_analyze.py ~/scara_experiments/exp3_<date>
Uses exp2_analyze.analyse() for switching distances and reaction times. Adds:
  measured speed  slope of the closest-point distance while the person walks in from 2.3 m to 1.3 m from the base
  margin          distance still left to the reach of arm + gripper (REACH_M) when the robot is actually slow:
                  YELLOW switching distance - speed x robot response after YELLOW (measured in the robot slowdown
                  experiment: mean ROBOT_T_MEAN, worst ROBOT_T_WORST) - REACH_M.  margin < 0 = robot too late.
Writes results.csv, results.md, graph_switching_vs_speed.png, graph_margin_vs_speed.png.
"""
import csv
import glob
import json
import os
import statistics as st
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from exp2_analyze import analyse, zones_cfg  # noqa: E402

REACH_M = 0.68                         # arm (0.60 m) + gripper/tool, from the base axis
ROBOT_T_MEAN, ROBOT_T_WORST = 1.40, 1.65   # YELLOW -> robot slow, measured (robot slowdown experiment)
INK, MUTED, GRID = '#1f1f1e', '#6b6a64', '#e4e3de'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True})


def first_approach(det):
    """Indices (i0, i1) of the first walk-in: from the first frame at >= 2.3 m to the first later frame at <= 1.3 m.
    Ignores anything before the person stood at the start (e.g. still at the bench from the previous trial) and any
    second walk-in later in the trial."""
    i0 = next((i for i, d in enumerate(det) if d[1] >= 2.3), None)
    if i0 is None:
        return None
    # last frame at >= 2.3 m before the person comes closer than 1.3 m = start of the walk-in
    i1 = next((i for i in range(i0, len(det)) if det[i][1] <= 1.3), None)
    if i1 is None:
        return None
    i0 = max(i for i in range(i0, i1) if det[i][1] >= 2.3)
    return i0, i1


def walking_speed(det, ap):
    if ap is None:
        return None
    pts = [(d[0], d[1]) for d in det[ap[0]:ap[1] + 1] if 1.3 <= d[1] <= 2.3]
    if len(pts) < 4 or pts[-1][0] - pts[0][0] < 0.4:
        return None
    t, x = np.array(pts).T
    return float(-np.polyfit(t, x, 1)[0])


def switch_on_approach(a, ap, level):
    """Distance of the closest body point when the state first reached `level` during the first walk-in, and the
    reaction time (camera data age + zone logic) from the boundary crossing to the first safe state (RED or FAULT)."""
    det, states = a['det'], a['states']
    t0 = det[ap[0]][0]
    sw = next(((t, s) for t, s, _ in states if t >= t0 and s >= level), None)
    if sw is None:
        return None, None
    before = [d for d in det if t0 <= d[0] <= sw[0] + 1e-6]
    dist = before[-1][1] if before else None
    react = None
    if level == 3:
        e = next((d for d in det if d[0] >= t0 and d[2] >= 3), None)
        safe = next((t for t, s, _ in states if e is not None and t >= e[0] - 0.5 and s in (0, 3)), None)
        if e is not None and safe is not None:
            react = max(0.0, 1000 * (safe - e[0])) + 1000 * float(np.median([d[4] for d in det]))
    return dist, react


def main():
    root = os.path.expanduser(sys.argv[1].rstrip('/'))
    cfg, _ = zones_cfg()
    rows = []
    for folder in sorted(glob.glob(os.path.join(root, '[0-9][0-9]_*'))):
        if not os.path.exists(os.path.join(folder, 'trial.json')):
            continue
        meta = json.load(open(os.path.join(folder, 'trial.json')))
        a = analyse(folder, cfg)
        ap = first_approach(a['det'])
        v = walking_speed(a['det'], ap)
        y, _ = switch_on_approach(a, ap, 2) if ap else (None, None)
        r, react = switch_on_approach(a, ap, 3) if ap else (None, None)
        m_mean = (y - v * ROBOT_T_MEAN - REACH_M) if (y is not None and v) else None
        m_worst = (y - v * ROBOT_T_WORST - REACH_M) if (y is not None and v) else None
        rows.append(dict(name=meta['name'], planned=meta.get('speed_mps'), v=v, yellow=y, red=r,
                         reached_y=y is not None, reached_r=r is not None, react=react,
                         fault=a['fault_s'], m_mean=m_mean, m_worst=m_worst,
                         start=a['det'][ap[0]][0] if ap else None))
    if not rows:
        sys.exit('no trials')

    def fm(x, p=2):
        return '-' if x is None else f'{x:.{p}f}'
    hdr = ['Trial', 'Walk-in starts [s]', 'Planned [m/s]', 'Measured [m/s]', 'YELLOW at [m from base]', 'RED at [m from base]',
           'Boundary -> safe state [ms]', 'Margin, mean robot [m]', 'Margin, worst robot [m]', 'FAULT [s]']
    tab = [[r['name'], fm(r['start'], 1), fm(r['planned'], 1), fm(r['v']), fm(r['yellow']), fm(r['red']), fm(r['react'], 0),
            fm(r['m_mean']), fm(r['m_worst']), fm(r['fault'], 1)] for r in rows]
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as fh:
        csv.writer(fh).writerows([hdr] + tab)
    lines = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)] + ['| ' + ' | '.join(t) + ' |' for t in tab]
    n = len(rows)
    lines.append(f"\nYELLOW reached in {sum(r['reached_y'] for r in rows)}/{n}, RED in {sum(r['reached_r'] for r in rows)}/{n} trials")
    ok = [r for r in rows if r['v'] and r['m_worst'] is not None]
    if len(ok) >= 2:
        vs = np.array([r['v'] for r in ok]); ys = np.array([r['yellow'] for r in ok])
        k, c = np.polyfit(vs, ys, 1) if len(set(np.round(vs, 2))) > 1 else (0.0, float(ys.mean()))
        lines.append(f'YELLOW switching distance vs speed: {c:.2f} m {k:+.2f} m per m/s')
        for T, lab in ((ROBOT_T_MEAN, 'mean'), (ROBOT_T_WORST, 'worst')):
            vmax = (ys.mean() - REACH_M) / T
            lines.append(f'Largest safe approach speed with the {lab} robot response ({T:.2f} s): about {vmax:.2f} m/s')
        late = [r['name'] for r in ok if r['m_worst'] < 0]
        lines.append('Trials where the robot would be slow too late (worst case): ' + (', '.join(late) if late else 'none'))
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # graph 1: switching distance vs measured speed
    fig, ax = plt.subplots(figsize=(8, 4.6))
    for key, col, lab, bound in (('yellow', '#e8b400', 'YELLOW switched', 1.60), ('red', '#d63b2f', 'RED switched', 1.00)):
        pts = [(r['v'], r[key]) for r in rows if r['v'] and r[key] is not None]
        if pts:
            ax.scatter(*zip(*pts), s=60, color=col, edgecolor='white', linewidth=1.3, label=lab, zorder=3)
        ax.axhline(bound + 0.17, color=col, ls='--', lw=1.2)
    ax.set_xlabel('Measured walking speed [m/s]')
    ax.set_ylabel('Closest body point from the base [m]')
    ax.set_ylim(0.5, 2.2)
    ax.legend(frameon=False, loc='lower left')
    ax.set_title('Experiment 3 - where the zones switched at different walking speeds\n'
                 '(dashed = zone boundary + body radius)', loc='left', color=INK, fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_switching_vs_speed.png'), dpi=150)
    plt.close(fig)

    # graph 2: safety margin vs speed
    fig, ax = plt.subplots(figsize=(8, 4.6))
    ax.axhspan(-1.5, 0, color='#fbe4e4', zorder=0)
    ax.axhline(0, color=INK, lw=1)
    for key, col, lab in (('m_mean', '#2a78d6', f'robot response {ROBOT_T_MEAN:.2f} s (mean)'),
                          ('m_worst', '#eb6834', f'robot response {ROBOT_T_WORST:.2f} s (worst)')):
        pts = [(r['v'], r[key]) for r in rows if r['v'] and r[key] is not None]
        if pts:
            ax.scatter(*zip(*pts), s=55, color=col, edgecolor='white', linewidth=1.3, label=lab, zorder=3)
    ax.text(0.02, 0.04, 'below 0: robot still fast when the person reaches the arm', transform=ax.transAxes,
            fontsize=9, color='#a03030')
    ax.set_xlabel('Measured walking speed [m/s]')
    ax.set_ylabel('Distance left to the arm reach\nwhen the robot is slow [m]')
    ax.legend(frameon=False, loc='upper right')
    ax.set_title('Experiment 3 - safety margin at different walking speeds', loc='left', color=INK, fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_margin_vs_speed.png'), dpi=150)
    plt.close(fig)
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
