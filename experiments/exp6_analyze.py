#!/usr/bin/env python3
"""Experiment 6 (approach direction): results table + graphs from the folders written by exp_record.py.

  python3 experiments/exp6_analyze.py ~/scara_experiments/exp6_<date>

Writes into that folder: results.csv, results.md, graph_*.png, and timeline.png inside every trial folder.
"""
import csv
import glob
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np               # noqa: E402
import yaml                      # noqa: E402

STATE_COLOR = {0: '#9b59b6', 1: '#43a047', 2: '#f2c200', 3: '#e53935'}
LINE_TOL_DEG = 30   # detections within +-30 deg of the trial's direction line belong to the walker
LOST_M = 1.75      # RED ring 1.0 m + YELLOW ring band: person still inside the YELLOW ring when lost
ORDER = ['front', 'front-right', 'right', 'rear-right', 'rear', 'rear-left', 'left', 'front-left']
ANGLE = {'front': 90, 'front-right': 45, 'right': 0, 'rear-right': -45, 'rear': -90, 'rear-left': -135,
         'left': 180, 'front-left': 135}


def load(folder):
    meta = json.load(open(os.path.join(folder, 'trial.json')))
    st = list(csv.DictReader(open(os.path.join(folder, 'state.csv'))))
    det = list(csv.DictReader(open(os.path.join(folder, 'detections.csv'))))
    return meta, st, det


def on_line(d, angle_deg, tol=LINE_TOL_DEG):
    a = math.degrees(math.atan2(float(d['cy']), float(d['cx'])))
    return abs((a - angle_deg + 180) % 360 - 180) <= tol


def analyse_trial(folder):
    meta, st, det = load(folder)
    allp = [d for d in det if d['label'] == 'person']
    # only detections on this trial's walking line count: walking to the start mark, the person filming or
    # people in the background are elsewhere in the room
    pers = [d for d in allp if on_line(d, meta['angle_deg'])]
    objs = [d for d in det if d['label'] == 'object']
    r = {'trial': os.path.basename(folder), 'direction': meta['direction'], 'duration_s': meta['duration_s']}
    r['valid'] = meta['duration_s'] >= 3.0          # shorter = started/stopped by mistake, not a trial
    r['detected'] = bool(pers)
    r['frames_person'] = len(pers)
    r['frames_person_off_line'] = len(allp) - len(pers)
    if pers:
        dist = np.array([float(d['centroid_dist_base']) for d in pers])
        r['first_detection_m'] = round(float(dist[0]), 2)        # walking in from far: first sighting
        r['max_range_m'] = round(float(dist.max()), 2)
        r['closest_m'] = round(float(min(float(d['closest_dist_base']) for d in pers)), 2)
        ang = np.degrees(np.arctan2([float(d['cy']) for d in pers], [float(d['cx']) for d in pers]))
        r['measured_angle_deg'] = round(float(np.degrees(np.angle(np.mean(np.exp(1j * np.radians(ang)))))), 0)
        r['data_age_median_ms'] = round(float(np.median([float(d['data_age_s']) for d in pers])) * 1000)
    else:
        for k in ('first_detection_m', 'max_range_m', 'closest_m', 'measured_angle_deg', 'data_age_median_ms'):
            r[k] = None
    r['object_frames'] = len(objs)
    states = [int(s['state']) for s in st]
    r['reached_yellow'] = 2 in states or 3 in states
    r['reached_red'] = 3 in states
    for name, code in (('yellow_at_arm_m', 2), ('red_at_arm_m', 3)):
        v = next((float(s['min_dist_arm']) for s in st if int(s['state']) == code), None)
        r[name] = round(v, 2) if v is not None else None
    # RED -> GREEN directly: if the person was last seen close to the robot and not seen again, the camera LOST them
    # (blind area); if last seen far away (> LOST_M from the base) it is a normal release after leaving.
    lost = 0
    for a, b in zip(st, st[1:]):
        if a['state'] == '3' and b['state'] == '1':
            tt = float(b['t'])
            prev = [d for d in allp if float(d['t']) <= tt]          # any sighting counts for "lost"
            again = [d for d in allp if tt < float(d['t']) < tt + 3]
            if prev and float(prev[-1]['centroid_dist_base']) < LOST_M and not again:
                lost += 1
    r['lost_while_close'] = lost
    r['fault_s'] = round(states.count(0) / 20.0, 1)
    timeline(folder, meta, st, det)
    return r


def timeline(folder, meta, st, det):
    t = np.array([float(s['t']) for s in st])
    d = np.array([float(s['min_dist_arm']) for s in st])
    s = np.array([int(s['state']) for s in st])
    fig, ax = plt.subplots(figsize=(8, 3.2), dpi=120)
    for code, col in STATE_COLOR.items():
        m = s == code
        ax.scatter(t[m], np.where(d[m] < 0, np.nan, d[m]), s=6, color=col, label=['FAULT', 'GREEN', 'YELLOW', 'RED'][code])
    pt = [float(x['t']) for x in det if x['label'] == 'person']
    pd_ = [float(x['centroid_dist_base']) for x in det if x['label'] == 'person']
    ax.plot(pt, pd_, '.', color='0.4', ms=3, label='person distance from base')
    ax.set_xlabel('time [s]')
    ax.set_ylabel('distance [m]')
    ax.set_title(f"{meta['name']}: distance and zone state", fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7, loc='upper right', ncol=2)
    fig.tight_layout()
    fig.savefig(os.path.join(folder, 'timeline.png'))
    plt.close(fig)


def mean_or_nan(v):
    v = [x for x in v if x is not None]
    return float(np.mean(v)) if v else float('nan')


def main():
    root = os.path.expanduser(sys.argv[1])
    trials = sorted(p for p in glob.glob(os.path.join(root, '*')) if os.path.exists(os.path.join(p, 'trial.json')))
    rows = [analyse_trial(p) for p in trials]
    skipped = [r['trial'] for r in rows if not r['valid']]
    rows = [r for r in rows if r['valid']]
    if skipped:
        print('left out (shorter than 3 s, started by mistake):', ', '.join(skipped))
    if not rows:
        sys.exit('no trials found')
    keys = list(rows[0].keys())
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)

    by = {d: [r for r in rows if r['direction'] == d] for d in ORDER}
    by = {d: v for d, v in by.items() if v}
    # ---- summary table (Observation Table 6 of the experiment plan)
    lines = ['| Direction | Trials | Detected | First detection [m from base] | YELLOW at [m from arm] | '
             'RED at [m from arm] | Data age [ms] | Lost while close |',
             '|---|---|---|---|---|---|---|---|']
    for d, v in by.items():
        def f(k, fmt='{:.2f}'):
            x = mean_or_nan([r[k] for r in v])
            return '-' if math.isnan(x) else fmt.format(x)
        lines.append(f"| {d} | {len(v)} | {sum(r['detected'] for r in v)}/{len(v)} | {f('first_detection_m')} | "
                     f"{f('yellow_at_arm_m')} | {f('red_at_arm_m')} | {f('data_age_median_ms', '{:.0f}')} | "
                     f"{sum(r['lost_while_close'] for r in v)} |")
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # ---- graph 1: polar, first-detection range per direction
    fig = plt.figure(figsize=(6, 6), dpi=130)
    ax = fig.add_subplot(projection='polar')
    for d, v in by.items():
        a = math.radians(ANGLE[d])
        vals = [r['first_detection_m'] for r in v if r['first_detection_m'] is not None]
        ax.bar(a, mean_or_nan(vals) if vals else 0, width=math.radians(36), alpha=0.6,
               color='#1f77b4' if vals else '#bbbbbb', edgecolor='k')
        for x in vals:
            ax.plot(a, x, 'ko', ms=3)
        ax.text(a, 3.3, d, ha='center', va='center', fontsize=8)
    for rr, col in ((1.0, '#e53935'), (1.6, '#f2c200'), (2.4, '#43a047')):
        th = np.linspace(0, 2 * np.pi, 200)
        ax.plot(th, np.full_like(th, rr), color=col, lw=1)
    ax.set_ylim(0, 3.5)
    ax.set_title('Experiment 6: distance from the robot base at which\na person is first detected, per direction', fontsize=10)
    fig.savefig(os.path.join(root, 'graph_polar_detection_range.png'), bbox_inches='tight')
    plt.close(fig)

    # ---- graph 2: first-detection distance per direction vs the zone limits, losses marked
    fig, ax = plt.subplots(figsize=(8, 3.8), dpi=130)
    x = np.arange(len(by))
    vals = [mean_or_nan([r['first_detection_m'] for r in v]) for v in by.values()]
    ax.bar(x, vals, 0.6, color='#1f77b4', label='first detection (mean of trials)')
    for i, v in enumerate(by.values()):
        ax.plot([i] * len(v), [r['first_detection_m'] for r in v], 'ko', ms=3)
        lost = sum(r['lost_while_close'] for r in v)
        if lost:
            ax.text(i, vals[i] + 0.12, f'lost x{lost}', ha='center', color='#c62828', fontsize=8, fontweight='bold')
    for rr, col, lab in ((1.0, '#e53935', 'RED ring 1.0 m'), (1.6, '#f2c200', 'YELLOW ring 1.6 m'),
                         (2.4, '#43a047', 'monitored area 2.4 m')):
        ax.axhline(rr, color=col, lw=1.2, ls='--', label=lab)
    ax.set_xticks(x, list(by.keys()), rotation=30, ha='right')
    ax.set_ylabel('distance from robot base [m]')
    ax.set_ylim(0, 3.8)
    ax.legend(fontsize=7, ncol=2, loc='upper right')
    ax.grid(axis='y', alpha=0.3)
    ax.set_title('Experiment 6: how far out a person approaching from each direction is first detected', fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_detection_by_direction.png'))
    plt.close(fig)

    # ---- graph 3: top view of all person positions
    fig, ax = plt.subplots(figsize=(7, 7), dpi=130)
    cmap = plt.get_cmap('tab10')
    for i, (d, v) in enumerate(by.items()):
        xs, ys, ox, oy = [], [], [], []
        for r in v:
            _, _, det = load(os.path.join(root, r['trial']))
            for p in det:
                if p['label'] != 'person':
                    continue
                (xs if on_line(p, ANGLE[d]) else ox).append(float(p['cx']))
                (ys if on_line(p, ANGLE[d]) else oy).append(float(p['cy']))
        ax.scatter(ox, oy, s=3, color='0.8', zorder=1)
        ax.scatter(xs, ys, s=5, color=cmap(i), label=d, zorder=2)
        a_ = math.radians(ANGLE[d])
        ax.plot([0, 3.2 * math.cos(a_)], [0, 3.2 * math.sin(a_)], color=cmap(i), lw=0.6, ls=':')
    for rr, col in ((1.0, '#e53935'), (1.6, '#f2c200'), (2.4, '#43a047')):
        th = np.linspace(0, 2 * np.pi, 200)
        ax.plot(rr * np.cos(th), rr * np.sin(th), color=col, lw=1)
    ax.plot(0, 0, 'ks', ms=8)
    try:
        c = yaml.safe_load(open(os.path.expanduser('~/scara_calibration.yaml')))
        ax.plot(c['translation'][0], c['translation'][1], 'k^', ms=10)
        ax.annotate('camera', (c['translation'][0], c['translation'][1]), xytext=(6, -12), textcoords='offset points')
    except Exception:  # noqa: BLE001
        pass
    ax.set_aspect('equal')
    ax.set_xlim(-3.5, 3.5)
    ax.set_ylim(-3, 4)
    ax.grid(alpha=0.3)
    ax.set_xlabel('X [m] (robot base frame)')
    ax.set_ylabel('Y [m]')
    ax.legend(fontsize=7, markerscale=3, loc='upper right')
    ax.set_title('Experiment 6: detections per approach line (grey: walking to the start mark / other people)', fontsize=9)
    fig.savefig(os.path.join(root, 'graph_topview_detections.png'), bbox_inches='tight')
    plt.close(fig)
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
