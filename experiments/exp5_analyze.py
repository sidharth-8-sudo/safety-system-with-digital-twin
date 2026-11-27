#!/usr/bin/env python3
"""Experiment 5 (zone size): arm-following zone RED = s, YELLOW = s + 0.5 m from the arm, fixed base rings off.

Usage: python3 exp5_analyze.py ~/scara_experiments/exp5_<date>
Per trial (first walk-in only): distance from the arm when YELLOW / RED switched (as reported by the zone monitor,
i.e. body radius already subtracted), compared with the configured size; reaction time; walking speed; and the margin
left when the robot is actually slow: YELLOW switch distance - speed x robot response (ROBOT_T_MEAN / WORST, measured
in the robot slowdown experiment). Margin < 0: the person reaches the arm before the robot is slow.
Writes results.csv, results.md, graph_switching_vs_size.png, graph_margin_vs_size.png.
"""
import csv
import glob
import json
import os
import statistics as st
import sys

import matplotlib
import yaml
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from exp2_analyze import analyse  # noqa: E402
from exp3_analyze import ROBOT_T_MEAN, ROBOT_T_WORST, first_approach, switch_on_approach, walking_speed  # noqa: E402
from scara_safety.zones import zone_config_from_dict  # noqa: E402
from scara_safety.kinematics import distance_to_arm_2d  # noqa: E402

INK, MUTED, GRID = '#1f1f1e', '#6b6a64', '#e4e3de'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True})


def arm_dist_at_switch(a, ap, level, folder, cfg, q):
    """(walker's distance from the arm, what triggered the switch) when the state first reached `level`.
    Walker = person detection at/just before the switch (body radius subtracted, as the zone monitor does).
    Trigger = the detection (person or depth object) nearest to the arm at that moment."""
    t0 = a['det'][ap[0]][0]
    ts = next((t for t, s, d in a['states'] if t >= t0 and s >= level), None)
    if ts is None:
        return None, None
    best_p, best_any = None, None
    for d in csv.DictReader(open(os.path.join(folder, 'detections.csv'))):
        t = float(d['t'])
        if not (ts - 0.25 <= t <= ts + 1e-6):
            continue
        r = float(d.get('body_radius') or 0) or 0.15
        arm = max(0.0, distance_to_arm_2d((float(d['px']), float(d['py']), float(d['cz'])), q, cfg.geometry) - r)
        if d['label'] == 'person' and (best_p is None or t >= best_p[0]):
            best_p = (t, arm)
        if best_any is None or arm < best_any[1]:
            best_any = (d['label'], arm)
    return (best_p[1] if best_p else None), (best_any[0] if best_any else None)


def main():
    root = os.path.expanduser(sys.argv[1].rstrip('/'))
    rows = []
    for folder in sorted(glob.glob(os.path.join(root, '[0-9][0-9]_*'))):
        if not os.path.exists(os.path.join(folder, 'trial.json')):
            continue
        meta = json.load(open(os.path.join(folder, 'trial.json')))
        zf = meta.get('zones_file') or os.path.join(root, f"zones_red{meta['red_m']:.1f}.yaml")
        cfg = zone_config_from_dict(yaml.safe_load(open(zf)))
        a = analyse(folder, cfg)
        ap = first_approach(a['det'])
        note = ''
        if ap is None and a['det'] and a['det'][0][1] >= 1.6:
            # walk-in already under way when the recording started (zone monitor was being swapped)
            i1 = next((i for i, d in enumerate(a['det']) if d[1] <= 1.3), None)
            if i1 is not None:
                ap, note = (0, i1), 'walk-in started before the recording'
        v = walking_speed(a['det'], ap) if ap else None
        q = [meta['joints'][f'joint{i}'] for i in range(1, 5)]
        y, ytrig = arm_dist_at_switch(a, ap, 2, folder, cfg, q) if ap else (None, None)
        r, rtrig = arm_dist_at_switch(a, ap, 3, folder, cfg, q) if ap else (None, None)
        trig = '/'.join(x or '-' for x in (ytrig, rtrig))
        react = switch_on_approach(a, ap, 3)[1] if ap else None
        rows.append(dict(trig=trig, note=note, name=meta['name'], red=meta['red_m'], yellow=meta['yellow_m'], v=v, y=y, r=r, react=react,
                         fault=a['fault_s'], m_mean=(y - v * ROBOT_T_MEAN) if (y is not None and v) else None,
                         m_worst=(y - v * ROBOT_T_WORST) if (y is not None and v) else None))
    if not rows:
        sys.exit('no trials')

    def fm(x, p=2):
        return '-' if x is None else f'{x:.{p}f}'
    hdr = ['Trial', 'RED set [m]', 'YELLOW set [m]', 'Walker at YELLOW [m from arm]', 'Walker at RED [m from arm]',
           'Triggered by (YELLOW/RED)',
           'Walking speed [m/s]', 'Crossing -> safe state [ms]', 'Margin, mean robot [m]', 'Margin, worst robot [m]',
           'FAULT [s]', 'Note']
    tab = [[x['name'], fm(x['red'], 1), fm(x['yellow'], 1), fm(x['y']), fm(x['r']), x['trig'], fm(x['v']), fm(x['react'], 0),
            fm(x['m_mean']), fm(x['m_worst']), fm(x['fault'], 1), x['note']] for x in rows]
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as fh:
        csv.writer(fh).writerows([hdr] + tab)
    lines = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)] + ['| ' + ' | '.join(t) + ' |' for t in tab]
    sizes = sorted({x['red'] for x in rows})
    lines.append('\nPer size (mean of its trials):')
    for s in sizes:
        rs = [x for x in rows if x['red'] == s]
        mean = lambda k: (lambda v: st.mean(v) if v else None)([x[k] for x in rs if x[k] is not None])  # noqa: E731
        lines.append(f"  RED {s:.1f} / YELLOW {s + 0.5:.1f} m: YELLOW switched at {fm(mean('y'))} m, RED at "
                     f"{fm(mean('r'))} m from the arm; margin {fm(mean('m_mean'))} m (mean robot), "
                     f"{fm(mean('m_worst'))} m (worst robot); RED reached {sum(x['r'] is not None for x in rs)}/{len(rs)}")
    lines.append('\nYELLOW size needed (distance from the arm) so that the robot is slow before contact:')
    for v in (0.5, 1.0, 1.6):
        lines.append(f'  walking {v:.1f} m/s: {v * ROBOT_T_MEAN:.2f} m (mean robot response {ROBOT_T_MEAN} s), '
                     f'{v * ROBOT_T_WORST:.2f} m (worst {ROBOT_T_WORST} s), about {v * 0.4:.2f} m if the robot reacted '
                     f'within its current move (~0.4 s in total, estimate)')
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # graph 1: measured vs configured
    fig, ax = plt.subplots(figsize=(7.5, 5))
    ax.plot([0.2, 1.7], [0.2, 1.7], color=MUTED, ls='--', lw=1.1, label='switch exactly at the set size')
    for key, set_key, col, lab in (('y', 'yellow', '#e8b400', 'YELLOW'), ('r', 'red', '#d63b2f', 'RED')):
        pts = [(x[set_key], x[key]) for x in rows if x[key] is not None]
        if pts:
            ax.scatter(*zip(*pts), s=65, color=col, edgecolor='white', linewidth=1.3, label=f'{lab} switched', zorder=3)
    ax.set_xlabel('Configured zone size [m from the arm]')
    ax.set_ylabel("Walker's distance from the arm at the switch [m]")
    ax.legend(frameon=False, loc='upper left')
    ax.set_title('Experiment 5 - measured vs configured zone size', loc='left', fontweight='bold', color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_switching_vs_size.png'), dpi=150)
    plt.close(fig)

    # graph 2: margin vs size
    fig, ax = plt.subplots(figsize=(8, 4.6))
    ax.axhspan(-2, 0, color='#fbe4e4', zorder=0)
    ax.axhline(0, color=INK, lw=1)
    for key, col, off, lab in (('m_mean', '#2a78d6', -0.02, f'robot response {ROBOT_T_MEAN} s (mean)'),
                               ('m_worst', '#eb6834', 0.02, f'robot response {ROBOT_T_WORST} s (worst)')):
        pts = [(x['yellow'] + off, x[key]) for x in rows if x[key] is not None]
        if pts:
            ax.scatter(*zip(*pts), s=55, color=col, edgecolor='white', linewidth=1.3, label=lab, zorder=3)
    ax.set_xticks([s + 0.5 for s in sizes], [f'RED {s:.1f}\nYELLOW {s + 0.5:.1f}' for s in sizes])
    ax.set_ylabel('Distance left to the arm\nwhen the robot is slow [m]')
    ax.text(0.02, 0.05, 'below 0: person at the arm before the robot is slow', transform=ax.transAxes, fontsize=9,
            color='#a03030')
    ax.legend(frameon=False, loc='upper left')
    allm = [x[k] for x in rows for k in ('m_mean', 'm_worst') if x[k] is not None]
    ax.set_ylim(min(-0.3, min(allm) - 0.1), max(allm) + 0.15)
    ax.set_title('Experiment 5 - safety margin for each zone size', loc='left', fontweight='bold', color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_margin_vs_size.png'), dpi=150)
    plt.close(fig)
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
