#!/usr/bin/env python3
"""Experiment 9 (conventional operation vs camera link): robot behaviour while a person is in the zone.

Usage: python3 exp9_analyze.py ~/scara_experiments/exp9_<date>
Per trial (robot running, person walks to the RED line): normal tool speed before the person arrives, tool speed
while the person is in YELLOW/RED, time and distance the robot still moves at full speed (> FULL_FRAC of normal)
while the person is in the zone, and whether / when the robot slowed down.
Writes results.csv, results.md, graph_full_speed_in_zone.png, graph_speed_timelines.png.
"""
import csv
import glob
import json
import math
import os
import statistics as st
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from exp4_analyze import MOVING, load  # noqa: E402

FULL_FRAC = 0.6
ZC = {0: '#9b59b6', 1: '#3a9d4f', 2: '#e8b400', 3: '#d63b2f'}
COL = {'conventional': '#6b6a64', 'camera_link': '#2a78d6'}
INK, MUTED, GRID = '#1f1f1e', '#6b6a64', '#e4e3de'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True})


def analyse(folder):
    meta, states, pos, bits, speed = load(folder)
    out = dict(name=meta['name'], cond=meta.get('condition', meta['name'].rsplit('_', 1)[0]), states=states,
               speed=speed, bits=bits)
    # walk-in = first YELLOW/RED after the first GREEN phase (a trial can start with the walker still near)
    t_green = next((t for t, s in states if s == 1), None)
    t_in = next((t for t, s in states if t_green is not None and t > t_green and s in (2, 3)), None)
    out['t_in'] = t_in
    if t_in is None:
        return out
    t_out = next((t for t, s in states if t > t_in and s == 1 and all(ss == 1 for tt, ss in states if tt >= t)),
                 states[-1][0])
    out['in_zone_s'] = t_out - t_in
    before = sorted(v for t, v in speed if v > MOVING and t_in - 6 <= t < t_in)
    vn = before[int(0.75 * (len(before) - 1))] if before else None
    out['v_normal'] = vn
    inside = [(t, v) for t, v in speed if t_in <= t <= t_out]
    mov = sorted(v for _, v in inside if v > MOVING)
    out['v_zone'] = mov[int(0.75 * (len(mov) - 1))] if mov else None
    if vn:
        lim = FULL_FRAC * vn
        dt = [(b[0] - a[0], a[1]) for a, b in zip(inside, inside[1:])]
        out['full_s'] = sum(d for d, v in dt if v > lim)
        seg = [p for p in pos if t_in <= p[0] <= t_out]
        out['full_mm'] = sum(math.dist(a[1:], b[1:]) for a, b in zip(seg, seg[1:])
                             if any(abs(t - a[0]) < 0.15 and v > lim for t, v in speed))
        out['moved_mm'] = sum(math.dist(a[1:], b[1:]) for a, b in zip(seg, seg[1:]))
        run, slow_t = None, None
        for t, v in inside:
            if v <= lim:
                run = t if run is None else run
                if t - run >= 0.5:
                    slow_t = run
                    break
            else:
                run = None
        # only a real slowdown counts (speed in the zone at the slow level), not the pauses between moves
        really_slow = out['v_zone'] is not None and out['v_zone'] <= 0.4 * vn
        out['slowed_after_s'] = (slow_t - t_in) if (slow_t is not None and really_slow) else None
    out['cam_clear_off'] = any(c == 0 for t, c, _ in bits if t_in <= t <= t_out) if bits else None
    return out


def main():
    root = os.path.expanduser(sys.argv[1].rstrip('/'))
    trials = [analyse(t) for t in sorted(glob.glob(os.path.join(root, '[0-9][0-9]_*')))
              if os.path.exists(os.path.join(t, 'trial.json')) and os.path.exists(os.path.join(t, 'robot.csv'))]
    if not trials:
        sys.exit('no trials with robot data')

    def fm(x, p=0):
        return '-' if x is None else f'{x:.{p}f}'
    hdr = ['Trial', 'Condition', 'Person in zone [s]', 'Normal speed [mm/s]', 'Speed in zone [mm/s]',
           'Full speed while person in zone [s]', 'Distance at full speed [mm]', 'Robot slow after [s]',
           'CAM_CLEAR went off']
    tab = [[t['name'], t['cond'], fm(t.get('in_zone_s'), 1), fm(t.get('v_normal')), fm(t.get('v_zone')),
            fm(t.get('full_s'), 1), fm(t.get('full_mm')), fm(t.get('slowed_after_s'), 1),
            {True: 'yes', False: 'no', None: '-'}[t.get('cam_clear_off')]] for t in trials]
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as fh:
        csv.writer(fh).writerows([hdr] + tab)
    lines = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)] + ['| ' + ' | '.join(r) + ' |' for r in tab]
    conds = [c for c in ('conventional', 'camera_link') if any(t['cond'] == c for t in trials)]
    summ = {}
    lines.append('\nPer condition (mean of its trials):')
    for c in conds:
        ts = [t for t in trials if t['cond'] == c]
        mean = lambda k: (lambda v: st.mean(v) if v else None)([t[k] for t in ts if t.get(k) is not None])  # noqa: E731
        summ[c] = {k: mean(k) for k in ('in_zone_s', 'v_normal', 'v_zone', 'full_s', 'full_mm', 'slowed_after_s')}
        s = summ[c]
        lines.append(f"  {c}: person in zone {fm(s['in_zone_s'], 1)} s; speed {fm(s['v_normal'])} -> {fm(s['v_zone'])} "
                     f"mm/s; full speed for {fm(s['full_s'], 1)} s / {fm(s['full_mm'])} mm while the person was in the "
                     f"zone; robot slow after {fm(s['slowed_after_s'], 1)} s ({sum(t.get('slowed_after_s') is not None for t in ts)}/{len(ts)} trials)")
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # graph 1: full-speed time and speed in zone per condition
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.2))
    for ax, key, lab in ((axs[0], 'full_s', 'Time at full speed while a\nperson is in YELLOW/RED [s]'),
                         (axs[1], 'v_zone', 'Robot tool speed while a\nperson is in YELLOW/RED [mm/s]')):
        for i, c in enumerate(conds):
            vals = [t[key] for t in trials if t['cond'] == c and t.get(key) is not None]
            ax.bar(i, st.mean(vals) if vals else 0, 0.55, color=COL[c], zorder=3)
            ax.scatter([i] * len(vals), vals, color=INK, s=18, zorder=4)
            if vals:
                ax.text(i, st.mean(vals), f' {st.mean(vals):.1f}' if key == 'full_s' else f' {st.mean(vals):.0f}',
                        ha='left', va='bottom', fontsize=9, color=INK)
        ax.set_xticks(range(len(conds)), [c.replace('_', ' ') for c in conds])
        ax.set_ylabel(lab)
        ax.grid(axis='x', visible=False)
    fig.suptitle('Experiment 8 - conventional operation vs camera link (bars = mean, dots = trials)', x=0.02,
                 ha='left', fontsize=12, color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_full_speed_in_zone.png'), dpi=150)
    plt.close(fig)

    # graph 2: speed timelines
    n = len(trials)
    fig, axs = plt.subplots((n + 1) // 2, 2, figsize=(12, 2.9 * ((n + 1) // 2) + 0.5), squeeze=False, sharey=True)
    for ax, t in zip(axs.flat, trials):
        stt = t['states']
        for (t0, s0), (t1, _) in zip(stt, stt[1:]):
            ax.axvspan(t0, t1, color=ZC[s0], alpha=0.15, lw=0)
        ax.plot([p[0] for p in t['speed']], [p[1] for p in t['speed']], color=COL[t['cond']], lw=1.3)
        ax.set_title(t['name'].replace('_', ' '), loc='left', fontsize=10, fontweight='bold', color=INK)
    for ax in axs.flat[n:]:
        ax.set_visible(False)
    for ax in axs[:, 0]:
        ax.set_ylabel('Tool speed [mm/s]')
    for ax in axs[-1, :]:
        ax.set_xlabel('Time in trial [s]')
    fig.suptitle('Experiment 8 - robot tool speed (background = zone state)', x=0.02, ha='left', fontsize=12, color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_speed_timelines.png'), dpi=150)
    plt.close(fig)
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
