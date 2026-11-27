#!/usr/bin/env python3
"""Experiment 7 (lighting): detection and zone switching under different light.

Usage: python3 exp7_analyze.py ~/scara_experiments/exp7_<date>
Per trial: image brightness (median grey level of the camera video, overlay bar excluded), share of the walk-in
time in which the person detector saw someone vs. only the depth-intrusion node saw something, how far away the
walker was first detected, YELLOW / RED switching distance on the first walk-in, FAULT time.
Writes results.csv, results.md, graph_detection_by_lighting.png, graph_switching_by_lighting.png.
"""
import csv
import glob
import json
import os
import statistics as st
import sys

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from exp2_analyze import analyse, zones_cfg  # noqa: E402
from exp3_analyze import first_approach, switch_on_approach, walking_speed  # noqa: E402

ORDER = ['normal', 'dark', 'bright', 'backlight']
INK, MUTED, GRID = '#1f1f1e', '#6b6a64', '#e4e3de'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True})


def brightness(folder):
    cap = cv2.VideoCapture(os.path.join(folder, 'camera.mp4'))
    vals, k = [], 0
    while True:
        ok, img = cap.read()
        if not ok:
            break
        if k % 5 == 0:
            vals.append(float(np.median(cv2.cvtColor(img[40:], cv2.COLOR_BGR2GRAY))))
        k += 1
    return st.median(vals) if vals else None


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
        st_rows = [(float(r['t']), int(r['n_persons']), int(r['n_objects']))
                   for r in csv.DictReader(open(os.path.join(folder, 'state.csv')))]
        person = depth_only = None
        if ap:
            t0, t1 = a['det'][ap[0]][0], a['det'][ap[1]][0] + 2.0     # walk-in until 2 s after 1.3 m
            win = [r for r in st_rows if t0 <= r[0] <= t1]
            if win:
                person = 100 * sum(r[1] > 0 for r in win) / len(win)
                depth_only = 100 * sum(r[1] == 0 and r[2] > 0 for r in win) / len(win)
        dets = list(csv.DictReader(open(os.path.join(folder, 'detections.csv'))))
        far = max((float(d['closest_dist_base']) for d in dets if d['label'] == 'person'), default=None)
        y = switch_on_approach(a, ap, 2)[0] if ap else None
        r_, react = switch_on_approach(a, ap, 3) if ap else (None, None)
        source = 'person detector'
        if ap is None and dets:
            # no person detection (e.g. dark): follow the depth-intrusion detections instead
            source = 'depth only'
            track = {}
            for d in dets:
                t, dist = float(d['t']), float(d['closest_dist_base'])
                track[t] = min(dist, track.get(t, 99.0))
            track = sorted(track.items())
            states = a['states']
            def at_switch(level):
                ts = next((t for t, s_, _ in states if s_ >= level), None)
                prev = [dd for tt, dd in track if tt <= ts + 1e-6] if ts is not None else []
                return prev[-1] if prev else None
            y, r_ = at_switch(2), at_switch(3)
            far = track[0][1]                               # distance when first detected
            t_red = next((t for t, s_, _ in states if s_ == 3), track[-1][0])
            win = [r for r in st_rows if track[0][0] <= r[0] <= t_red + 2.0]
            if win:
                person = 100 * sum(r[1] > 0 for r in win) / len(win)
                depth_only = 100 * sum(r[1] == 0 and r[2] > 0 for r in win) / len(win)
        rows.append(dict(name=meta['name'], cond=meta.get('lighting', meta['name'].rsplit('_', 1)[0]),
                         bright=brightness(folder), person=person, depth_only=depth_only, far=far, yellow=y, red=r_,
                         react=react, v=walking_speed(a['det'], ap) if ap else None, fault=a['fault_s'],
                         approach=ap is not None, source=source))
    if not rows:
        sys.exit('no trials')

    def fm(x, p=2):
        return '-' if x is None else f'{x:.{p}f}'
    hdr = ['Trial', 'Detected by', 'Brightness [0-255]', 'Person detector [% of walk-in]', 'Depth only [%]',
           'First seen at [m]', 'YELLOW at [m]', 'RED at [m]', 'Crossing -> safe state [ms]', 'FAULT [s]']
    tab = [[r['name'], r['source'], fm(r['bright'], 0), fm(r['person'], 0), fm(r['depth_only'], 0), fm(r['far']), fm(r['yellow']),
            fm(r['red']), fm(r['react'], 0), fm(r['fault'], 1)] for r in rows]
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as fh:
        csv.writer(fh).writerows([hdr] + tab)
    lines = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)] + ['| ' + ' | '.join(t) + ' |' for t in tab]
    conds = [c for c in ORDER if any(r['cond'] == c for r in rows)] + \
            sorted({r['cond'] for r in rows} - set(ORDER))
    lines.append('\nPer condition (mean of its trials):')
    summ = {}
    for c in conds:
        rs = [r for r in rows if r['cond'] == c]
        mean = lambda k: (lambda v: st.mean(v) if v else None)([r[k] for r in rs if r[k] is not None])  # noqa: E731
        summ[c] = {k: mean(k) for k in ('bright', 'person', 'depth_only', 'far', 'yellow', 'red', 'react', 'fault')}
        summ[c]['n'] = len(rs)
        summ[c]['red_n'] = sum(r['red'] is not None for r in rs)
        s = summ[c]
        lines.append(f"  {c}: brightness {fm(s['bright'], 0)}, person detector {fm(s['person'], 0)} % / depth only "
                     f"{fm(s['depth_only'], 0)} %, seen from {fm(s['far'])} m, YELLOW {fm(s['yellow'])} m, RED "
                     f"{fm(s['red'])} m ({s['red_n']}/{s['n']}), reaction {fm(s['react'], 0)} ms, FAULT {fm(s['fault'], 1)} s")
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # graph 1: how the walker was detected, per condition
    x = np.arange(len(conds))
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    p = [summ[c]['person'] or 0 for c in conds]
    q = [summ[c]['depth_only'] or 0 for c in conds]
    ax.bar(x, p, 0.55, color='#2a78d6', label='person detector (colour image)', zorder=3)
    ax.bar(x, q, 0.55, bottom=p, color='#eb6834', label='depth intrusion only (infrared depth)', zorder=3,
           edgecolor='white', linewidth=2)
    for i, c in enumerate(conds):
        ax.text(i, p[i] + q[i] + 2, f"brightness {fm(summ[c]['bright'], 0)}", ha='center', fontsize=9, color=MUTED)
    ax.set_xticks(x, conds)
    ax.set_ylim(0, 118)
    ax.set_ylabel('Share of the walk-in time [%]')
    ax.grid(axis='x', visible=False)
    ax.legend(frameon=False, loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=2)
    ax.set_title('Experiment 7 - how the walker was detected under different lighting', loc='left',
                 fontweight='bold', color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_detection_by_lighting.png'), dpi=150)
    plt.close(fig)

    # graph 2: switching distances per condition
    fig, ax = plt.subplots(figsize=(8.5, 4.4))
    for key, col, lab, b in (('yellow', '#e8b400', 'YELLOW switched', 1.77), ('red', '#d63b2f', 'RED switched', 1.17)):
        pts = [(conds.index(r['cond']) + (0.08 if key == 'red' else -0.08), r[key]) for r in rows if r[key] is not None]
        if pts:
            ax.scatter(*zip(*pts), s=60, color=col, edgecolor='white', linewidth=1.3, label=lab, zorder=3)
        ax.axhline(b, color=col, ls='--', lw=1.1)
    ax.set_xticks(x, conds)
    ax.set_ylim(0.5, 2.3)
    ax.set_ylabel('Closest body point from the base [m]')
    ax.legend(frameon=False, loc='lower right')
    ax.set_title('Experiment 7 - where the zones switched (dashed = expected)', loc='left', fontweight='bold',
                 color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_switching_by_lighting.png'), dpi=150)
    plt.close(fig)
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
