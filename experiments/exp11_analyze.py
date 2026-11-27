#!/usr/bin/env python3
"""Experiment 11 (static vs dynamic zone): robot running, camera link on, walker stands at the 1.5 m mark.

Usage: python3 exp11_analyze.py ~/scara_experiments/exp11_<date>
Per trial, over the standing phase (walker's closest point within STAND_M of the base):
  slowed [%]       share of time the zone state was YELLOW/RED (robot asked to slow down)
  robot speed      mean tool speed while standing vs. normal speed before the walker arrived
  switches         number of zone-state changes while standing
  arm dist (fast)  smallest distance between the walker and the arm while the state was GREEN (robot fast)
Writes results.csv, results.md, graph_static_vs_dynamic.png, graph_timelines.png.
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from exp2_analyze import analyse as zone_analyse  # noqa: E402
from exp4_analyze import MOVING, load  # noqa: E402
from scara_safety.zones import zone_config_from_dict  # noqa: E402

STAND_M = 1.75
ZC = {0: '#9b59b6', 1: '#3a9d4f', 2: '#e8b400', 3: '#d63b2f'}
COL = {'static': '#6b6a64', 'dynamic': '#2a78d6'}
INK, MUTED, GRID = '#1f1f1e', '#6b6a64', '#e4e3de'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True})


def analyse(folder):
    meta = json.load(open(os.path.join(folder, 'trial.json')))
    cfg = zone_config_from_dict(yaml.safe_load(open(meta['zones_file'])))
    za = zone_analyse(folder, cfg)
    _, _, pos, bits, speed = load(folder)
    rows = [(float(r['t']), int(r['state']), float(r['min_dist_arm']))
            for r in csv.DictReader(open(os.path.join(folder, 'state.csv')))]
    out = dict(name=meta['name'], mode=meta.get('zone_mode'), states=za['states'], speed=speed)
    near = [d[0] for d in za['det'] if d[1] <= STAND_M]
    if not near:
        return out
    t0, t1 = near[0], near[-1]
    out['stand_s'] = t1 - t0
    win = [r for r in rows if t0 <= r[0] <= t1]
    out['slowed_pct'] = 100 * sum(r[1] in (0, 2, 3) for r in win) / max(len(win), 1)
    out['switches'] = sum(1 for a, b in zip(win, win[1:]) if a[1] != b[1])
    fast = [r[2] for r in win if r[1] == 1 and r[2] >= 0]
    out['arm_fast'] = min(fast) if fast else None
    allarm = [r[2] for r in win if r[2] >= 0]
    out['arm_min'] = min(allarm) if allarm else None
    before = sorted(v for t, v in speed if v > MOVING and t0 - 6 <= t < t0)
    out['v_normal'] = before[int(0.75 * (len(before) - 1))] if before else None
    during = [v for t, v in speed if t0 <= t <= t1]
    out['v_mean'] = st.mean(during) if during else None
    mov = sorted(v for v in during if v > MOVING)
    out['v_moving'] = mov[int(0.75 * (len(mov) - 1))] if mov else None
    out['t0'], out['t1'] = t0, t1
    return out


def main():
    root = os.path.expanduser(sys.argv[1].rstrip('/'))
    trials = [analyse(t) for t in sorted(glob.glob(os.path.join(root, '[0-9][0-9]_*')))
              if os.path.exists(os.path.join(t, 'trial.json')) and os.path.exists(os.path.join(t, 'robot.csv'))]
    if not trials:
        sys.exit('no trials')

    def fm(x, p=0):
        return '-' if x is None else f'{x:.{p}f}'
    hdr = ['Trial', 'Zones', 'Standing [s]', 'Robot slowed [% of standing]', 'State changes', 'Normal speed [mm/s]',
           'Speed while standing, moving [mm/s]', 'Closest arm distance while fast [m]', 'Closest arm distance [m]']
    tab = [[t['name'], t['mode'], fm(t.get('stand_s'), 1), fm(t.get('slowed_pct')), fm(t.get('switches')),
            fm(t.get('v_normal')), fm(t.get('v_moving')), fm(t.get('arm_fast'), 2), fm(t.get('arm_min'), 2)]
           for t in trials]
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as fh:
        csv.writer(fh).writerows([hdr] + tab)
    lines = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)] + ['| ' + ' | '.join(r) + ' |' for r in tab]
    modes = [m for m in ('static', 'dynamic') if any(t['mode'] == m for t in trials)]
    summ = {}
    lines.append('\nPer zone type (mean of its trials):')
    for m in modes:
        ts = [t for t in trials if t['mode'] == m]
        mean = lambda k: (lambda v: st.mean(v) if v else None)([t[k] for t in ts if t.get(k) is not None])  # noqa: E731
        lo = lambda k: (lambda v: min(v) if v else None)([t[k] for t in ts if t.get(k) is not None])  # noqa: E731
        summ[m] = dict(slowed=mean('slowed_pct'), v_moving=mean('v_moving'), v_normal=mean('v_normal'),
                       switches=mean('switches'), arm_fast=lo('arm_fast'))
        s = summ[m]
        lines.append(f"  {m}: robot slowed {fm(s['slowed'])} % of the standing time, {fm(s['switches'], 1)} state changes; "
                     f"speed while standing {fm(s['v_moving'])} mm/s (normal {fm(s['v_normal'])}); closest the arm came "
                     f"while the robot was allowed fast: {fm(s['arm_fast'], 2)} m")
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    fig, axs = plt.subplots(1, 3, figsize=(12, 4.2))
    for ax, key, lab, p in ((axs[0], 'slowed_pct', 'Robot slowed while the\nperson stands [% of time]', 0),
                            (axs[1], 'v_moving', 'Robot speed while the\nperson stands [mm/s]', 0),
                            (axs[2], 'arm_fast', 'Closest arm distance while\nthe robot was fast [m]', 2)):
        for i, m in enumerate(modes):
            vals = [t[key] for t in trials if t['mode'] == m and t.get(key) is not None]
            if vals:
                ax.bar(i, st.mean(vals), 0.55, color=COL[m], zorder=3)
                ax.scatter([i] * len(vals), vals, color=INK, s=16, zorder=4)
                ax.text(i, st.mean(vals), f' {st.mean(vals):.{p}f}', ha='left', va='bottom', fontsize=9, color=INK)
            else:
                ax.text(i, 0.02, 'never fast', ha='center', va='bottom', fontsize=9, color=MUTED)
        ax.set_xticks(range(len(modes)), modes)
        ax.set_ylabel(lab)
        ax.grid(axis='x', visible=False)
    fig.suptitle('Experiment 10 - static vs dynamic zone (person standing at ~1.5 m, robot running)', x=0.02,
                 ha='left', fontsize=12, color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_static_vs_dynamic.png'), dpi=150)
    plt.close(fig)

    n = len(trials)
    fig, axs = plt.subplots((n + 1) // 2, 2, figsize=(12, 2.9 * ((n + 1) // 2) + 0.5), squeeze=False, sharey=True)
    for ax, t in zip(axs.flat, trials):
        stt = t['states']
        for (a, s0, _), (b, _, _) in zip(stt, stt[1:]):
            ax.axvspan(a, b, color=ZC[s0], alpha=0.15, lw=0)
        ax.plot([p[0] for p in t['speed']], [p[1] for p in t['speed']], color=COL.get(t['mode'], INK), lw=1.2)
        if t.get('t0') is not None:
            ax.axvspan(t['t0'], t['t1'], ymin=0.96, ymax=1.0, color=INK, alpha=0.6, lw=0)
        ax.set_title(t['name'].replace('_', ' '), loc='left', fontsize=10, fontweight='bold', color=INK)
    for ax in axs.flat[n:]:
        ax.set_visible(False)
    for ax in axs[:, 0]:
        ax.set_ylabel('Tool speed [mm/s]')
    for ax in axs[-1, :]:
        ax.set_xlabel('Time in trial [s]')
    fig.suptitle('Experiment 10 - robot speed (background = zone state, dark bar = person standing)', x=0.02,
                 ha='left', fontsize=12, color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_timelines.png'), dpi=150)
    plt.close(fig)
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
