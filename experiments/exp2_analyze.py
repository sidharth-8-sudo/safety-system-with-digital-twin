#!/usr/bin/env python3
"""Experiment 2 (safety-zone intrusion): trigger distances, reaction delays and graphs.

Usage: python3 exp2_analyze.py ~/scara_experiments/exp2_<date>
For every trial the recorded person points are run through the SAME zone logic as the zone monitor
(scara_safety.zones.classify_point, zones.yaml, recorded joints). That gives the moment the person actually crossed
each zone boundary; the recorded /safety/state gives the moment the system switched.
Writes results.csv, results.md, graph_trial_timelines.png, graph_trigger_distance.png, graph_reaction_time.png.
"""
import csv
import glob
import json
import os
import statistics as st
import sys
from collections import defaultdict

import matplotlib
import yaml
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from scara_safety.zones import classify_point, zone_config_from_dict  # noqa: E402

NAME = {0: 'FAULT', 1: 'GREEN', 2: 'YELLOW', 3: 'RED'}
ZC = {0: '#9b59b6', 1: '#3a9d4f', 2: '#e8b400', 3: '#d63b2f'}
INK, MUTED, GRID = '#1f1f1e', '#6b6a64', '#e4e3de'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True})
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']


def zones_cfg():
    raw = yaml.safe_load(open(os.path.join(get_package_share_directory('scara_safety'), 'config', 'zones.yaml')))
    return zone_config_from_dict(raw), raw


def analyse(folder, cfg):
    meta = json.load(open(os.path.join(folder, 'trial.json')))
    q = [meta['joints'][j] for j in JOINTS] if meta.get('joints') else None
    states = [(float(r['t']), int(r['state']), float(r['min_dist_arm'])) for r in
              csv.DictReader(open(os.path.join(folder, 'state.csv')))]
    frames = defaultdict(list)
    for r in csv.DictReader(open(os.path.join(folder, 'detections.csv'))):
        frames[float(r['t'])].append(r)  # persons AND depth objects: the zone monitor uses both
    det = []  # per person frame: t, closest distance from base, expected level, body radius, data age
    objs = []  # per object frame: t, expected level
    for t in sorted(frames):
        best = None
        for r in frames[t]:
            rad = float(r.get('body_radius') or 0) or 0.15
            lvl, _, _ = classify_point(cfg, (float(r['px']), float(r['py']), float(r['cz'])), rad, q)
            if r['label'] != 'person':
                objs.append((t, lvl))
                continue
            d = float(r['closest_dist_base'])
            if best is None or lvl > best[2] or (lvl == best[2] and d < best[1]):
                best = (t, d, lvl, rad, float(r['data_age_s']))
        if best:
            det.append(best)
    # expected level over time = max over persons and objects
    exp_seq = sorted([(d[0], d[2]) for d in det] + objs)

    def first(seq, cond):
        return next((x for x in seq if cond(x)), None)

    out = dict(name=meta['name'], direction=meta.get('direction', ''), start=meta.get('start', ''),
               duration=meta.get('duration_s', 0), frames=len(det), states=states, det=det, q=q,
               obj_frames=len({o[0] for o in objs}), fault_s=sum(1 for s in states if s[1] == 0) / 20.0,
               age_ms=1000 * st.median(d[4] for d in det) if det else None,
               radius=st.median(d[3] for d in det) if det else None)
    for lvl in (2, 3):
        e = first(exp_seq, lambda d: d[1] >= lvl)      # boundary crossed (zone logic on the recorded data)
        a = first(states, lambda s: s[1] >= lvl)        # system switched
        key = NAME[lvl].lower()
        out[f'{key}_reached'] = a is not None
        if a is not None:
            near = [d for d in det if d[0] <= a[0] + 1e-6]
            out[f'{key}_t'] = a[0]
            out[f'{key}_base'] = near[-1][1] if near else None
            out[f'{key}_arm'] = a[2]
        if e is not None and a is not None:
            out[f'{key}_delay_ms'] = 1000 * (a[0] - e[0])
        if lvl == 3 and e is not None:  # first SAFE reaction: RED, or FAULT (FAULT also slows the robot)
            safe = first(states, lambda s: s[0] >= e[0] - 0.5 and s[1] in (0, 3))
            if safe is not None:
                out['safe_delay_ms'] = max(0.0, 1000 * (safe[0] - e[0]))
                out['safe_state'] = NAME[safe[1]]
    # release on the way out: last expected RED frame -> state leaves RED; last expected >=YELLOW -> GREEN
    for lvl, key in ((3, 'red'), (2, 'yellow')):
        lastexp = [d for d in exp_seq if d[1] >= lvl]
        if lastexp and out.get(f'{key}_reached'):
            te = lastexp[-1][0]
            drop = first(states, lambda s: s[0] > te and 0 < s[1] < lvl)
            if drop:
                out[f'{key}_release_s'] = drop[0] - te
    out['min_base'] = min((d[1] for d in det), default=None)
    out['max_base'] = max((d[1] for d in det), default=None)
    return out


def main():
    root = os.path.expanduser(sys.argv[1].rstrip('/'))
    cfg, raw = zones_cfg()
    r_red = next(z['radius'] for z in raw['zones'] if z['level'] == 'RED')
    r_yel = next(z['radius'] for z in raw['zones'] if z['level'] == 'YELLOW')
    trials = [analyse(t, cfg) for t in sorted(glob.glob(os.path.join(root, '[0-9][0-9]_*'))) if
              os.path.exists(os.path.join(t, 'trial.json'))]
    if not trials:
        sys.exit('no trials found')

    # ---- table
    def fm(v, f='{:.2f}'):
        return '-' if v is None else f.format(v)
    hdr = ['Trial', 'Line', 'Start', 'YELLOW at [m from base]', 'RED at [m from base]', 'RED at [m from arm]',
           'Body r [m]', 'Delay Y [ms]', 'Delay R [ms]', 'Safe state (delay) [ms]', 'Data age [ms]', 'Release R->Y [s]', 'FAULT [s]']
    rows = []
    for i, t in enumerate(trials, 1):
        rows.append([str(i), t['direction'], t['start'][11:19], fm(t.get('yellow_base')), fm(t.get('red_base')),
                     fm(t.get('red_arm')), fm(t['radius']), fm(t.get('yellow_delay_ms'), '{:.0f}'),
                     fm(t.get('red_delay_ms'), '{:.0f}'),
                     (f"{t['safe_state']} ({t['safe_delay_ms']:.0f})" if t.get('safe_state') else '-'),
                     fm(t['age_ms'], '{:.0f}'),
                     fm(t.get('red_release_s'), '{:.1f}'), fm(t['fault_s'], '{:.1f}')])
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(hdr)
        w.writerows(rows)
    lines = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)] + ['| ' + ' | '.join(r) + ' |' for r in rows]
    n = len(trials)
    ny = sum(t['yellow_reached'] for t in trials)
    nr = sum(t['red_reached'] for t in trials)

    def stat(key):
        v = [t[key] for t in trials if t.get(key) is not None]
        return (st.mean(v), min(v), max(v), len(v)) if v else None
    lines.append(f'\nIntrusions detected: YELLOW {ny}/{n}, RED {nr}/{n} trials '
                 f'(zones: YELLOW cylinder {r_yel:.2f} m, RED cylinder {r_red:.2f} m from the base, '
                 f'arm margins {cfg.dynamic.yellow_margin:.2f}/{cfg.dynamic.red_margin:.2f} m, + body radius)')
    for key, lab in [('yellow_base', 'YELLOW trigger, closest body point from the base [m]'),
                     ('red_base', 'RED trigger, closest body point from the base [m]'),
                     ('yellow_delay_ms', 'zone logic delay to YELLOW [ms]'),
                     ('red_delay_ms', 'zone logic delay to RED [ms]'),
                     ('safe_delay_ms', 'zone logic delay to the first safe state, RED or FAULT [ms]'),
                     ('age_ms', 'camera -> detection data age [ms]'),
                     ('red_release_s', 'release RED -> YELLOW after leaving [s]')]:
        s = stat(key)
        if s:
            lines.append(f'{lab}: mean {s[0]:.2f}, min {s[1]:.2f}, max {s[2]:.2f} (n = {s[3]})')
    s1, s2 = stat('safe_delay_ms'), stat('age_ms')
    if s1 and s2:
        tot = [t['safe_delay_ms'] + t['age_ms'] for t in trials if t.get('safe_delay_ms') is not None]
        lines.append(f'Total reaction, boundary crossing -> safe state (data age + logic): mean {st.mean(tot):.0f} ms, '
                     f'worst {max(tot):.0f} ms')
    for t in trials:
        if t.get('safe_state') == 'FAULT':
            lines.append(f"Note {t['name']}: perception stale (FAULT) right at the RED boundary - the system went to "
                         f"FAULT after {t['safe_delay_ms']:.0f} ms and to RED after {t.get('red_delay_ms', 0):.0f} ms; "
                         f"FAULT {t['fault_s']:.1f} s in this trial.")
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # ---- graph 1: timelines, one panel per trial
    cols = 3
    rws = (n + cols - 1) // cols
    fig, axs = plt.subplots(rws, cols, figsize=(13, 3.0 * rws + 0.6), sharey=True, squeeze=False)
    for ax, t in zip(axs.flat, trials):
        st_ = t['states']
        for (t0, s0, _), (t1, _, _) in zip(st_, st_[1:]):
            ax.axvspan(t0, t1, color=ZC[s0], alpha=0.16, lw=0)
        rad = t['radius'] or 0.15
        ax.axhline(r_yel + rad, color=ZC[2], lw=1.3, ls='--')
        ax.axhline(r_red + rad, color=ZC[3], lw=1.3, ls='--')
        ax.plot([d[0] for d in t['det']], [d[1] for d in t['det']], color=INK, lw=1.6)
        for key, lvl in (('yellow', 2), ('red', 3)):
            if t.get(f'{key}_t') is not None and t.get(f'{key}_base') is not None:
                ax.plot(t[f'{key}_t'], t[f'{key}_base'], 'o', ms=8, color=ZC[lvl], mec='white', mew=1.5, zorder=5)
        ax.set_title(t['name'].replace('_', ' '), loc='left', fontsize=10, color=INK, fontweight='bold')
        ax.set_ylim(0, 3.2)
    for ax in axs.flat[n:]:
        ax.set_visible(False)
    for ax in axs[:, 0]:
        ax.set_ylabel('Closest body point\nfrom the base [m]')
    for ax in axs[-1, :]:
        ax.set_xlabel('Time in trial [s]')
    fig.suptitle('Experiment 2 - person distance and zone state per trial (background = state, dashed = zone '
                 'boundary YELLOW / RED + body radius, dot = switch)', x=0.02, ha='left', fontsize=11.5, color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_trial_timelines.png'), dpi=150)
    plt.close(fig)

    # ---- graph 2: trigger distance per trial vs boundary
    fig, ax = plt.subplots(figsize=(10, 4.6))
    x = list(range(1, n + 1))
    for key, lvl, rz in (('yellow', 2, r_yel), ('red', 3, r_red)):
        bx = [i for i, t in zip(x, trials) if t.get(f'{key}_base') is not None]
        by = [t[f'{key}_base'] for t in trials if t.get(f'{key}_base') is not None]
        bd = [rz + (t['radius'] or 0.15) for t in trials]
        ax.plot(x, bd, color=ZC[lvl], lw=1.3, ls='--', label=f'{NAME[lvl]} boundary ({rz:.1f} m + body radius)')
        ax.plot(bx, by, 'o', ms=9, color=ZC[lvl], mec='white', mew=1.5, label=f'{NAME[lvl]} switched at', zorder=4)
    ax.set_xticks(x, [t['name'].replace('_t', '\nt') for t in trials], fontsize=8.5)
    ax.set_ylim(0, 2.4)
    ax.set_ylabel('Closest body point from the base [m]')
    ax.legend(frameon=False, ncol=2, loc='upper center', bbox_to_anchor=(0.5, -0.2))
    ax.set_title('Experiment 2 - where the zone switched, per trial', loc='left', fontweight='bold', color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_trigger_distance.png'), dpi=150)
    plt.close(fig)

    # ---- graph 3: reaction time per trial (stacked: data age + zone logic)
    fig, ax = plt.subplots(figsize=(10, 4.6))
    age = [t['age_ms'] or 0 for t in trials]
    logic = [t.get('safe_delay_ms') or 0 for t in trials]
    ax.bar(x, age, width=0.6, color='#2a78d6', label='camera -> person detection (data age)', zorder=3)
    ax.bar(x, logic, width=0.6, bottom=age, color='#eb6834', label='zone logic -> safe state (RED, or FAULT where marked)', zorder=3,
           edgecolor='white', linewidth=2)
    for i, (a, b) in enumerate(zip(age, logic), 1):
        ax.text(i, a + b + 6, f'{a + b:.0f}' + ('\nFAULT' if trials[i - 1].get('safe_state') == 'FAULT' else ''),
                ha='center', va='bottom', fontsize=8.5, color=INK)
    ax.set_xticks(x, [t['name'].replace('_t', '\nt') for t in trials], fontsize=8.5)
    ax.set_ylabel('Time [ms]')
    ax.set_ylim(0, max(a + b for a, b in zip(age, logic)) * 1.25)
    ax.grid(axis='x', visible=False)
    ax.legend(frameon=False, ncol=2, loc='upper center', bbox_to_anchor=(0.5, -0.2))
    ax.set_title('Experiment 2 - reaction time from the RED boundary crossing to the safe state', loc='left', fontweight='bold',
                 color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_reaction_time.png'), dpi=150)
    plt.close(fig)
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
