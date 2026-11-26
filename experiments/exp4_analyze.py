#!/usr/bin/env python3
"""Experiment 4 (robot slowdown when a person enters): reaction chain, speeds, distance travelled, graphs.

Usage: python3 exp4_analyze.py ~/scara_experiments/exp4_<date>
Per trial (state.csv, robot.csv = tool position from the PLC, plc_bits.csv = D201 CAM_CLEAR):
  t_zone  first state that is not GREEN (YELLOW / RED / FAULT all clear CAM_CLEAR)
  t_bit   CAM_CLEAR 1 -> 0 in the PLC (robot input 543)
  t_slow  robot tool speed stays at <= SLOW_FRAC of its normal speed (while moving) for >= 0.5 s
  distance travelled by the tool between t_zone and t_slow; release: person gone -> CAM_CLEAR 1 -> fast again.
Writes results.csv, results.md, graph_speed_timelines.png, graph_reaction_chain.png.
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

ZC = {0: '#9b59b6', 1: '#3a9d4f', 2: '#e8b400', 3: '#d63b2f'}
INK, MUTED, GRID = '#1f1f1e', '#6b6a64', '#e4e3de'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True})
SLOW_FRAC = 0.4
MOVING = 5.0  # mm/s


def load(folder):
    rd = lambda n: list(csv.DictReader(open(os.path.join(folder, n))))  # noqa: E731
    meta = json.load(open(os.path.join(folder, 'trial.json')))
    states = [(float(r['t']), int(r['state'])) for r in rd('state.csv')]
    pos = [(float(r['t']), float(r['x_mm']), float(r['y_mm']), float(r['z_mm'])) for r in rd('robot.csv')]
    bits = [(float(r['t']), int(r['cam_clear']), int(r['cam_alive'])) for r in rd('plc_bits.csv')]
    # positions change only when the PLC has new data: drop repeats, then speed over a 0.25 s window
    uniq = [pos[0]] if pos else []
    for p in pos[1:]:
        if p[1:] != uniq[-1][1:]:
            uniq.append(p)
    speed = []
    j = 0
    for i, p in enumerate(uniq):
        while uniq[j][0] < p[0] - 0.25:
            j += 1
        if i > j:
            d = sum(math.dist(uniq[k][1:], uniq[k + 1][1:]) for k in range(j, i))
            speed.append(((p[0] + uniq[j][0]) / 2, d / (p[0] - uniq[j][0])))  # time = window centre
    return meta, states, uniq, bits, speed


def analyse(folder):
    meta, states, pos, bits, speed = load(folder)
    out = dict(name=meta['name'], start=meta.get('start', ''), states=states, bits=bits, speed=speed)
    # trigger = the PERSON entering (first YELLOW/RED); FAULT phases are counted separately
    t_zone = next((t for t, s in states if s in (2, 3)), None)
    out['fault_s'] = sum(1 for _, s in states if s == 0) / 20.0
    out['fault_before'] = t_zone is not None and any(s == 0 for t, s in states if t < t_zone)
    # normal speed = 75th percentile of the moving speed in the 6 s before the person arrived
    fast = sorted(v for t, v in speed if v > MOVING and (t_zone is None or t_zone - 6 <= t < t_zone))
    out['v_fast'] = fast[int(0.75 * (len(fast) - 1))] if fast else None
    out['t_zone'] = t_zone
    if t_zone is None:
        return out
    out['zone'] = {2: 'YELLOW', 3: 'RED'}[next(s for t, s in states if t == t_zone)]
    prev = 1
    for t, c, _ in bits:
        if t >= t_zone - 0.5 and prev == 1 and c == 0:
            out['t_bit'] = t
            break
        prev = c
    alive = [a for t, _, a in bits]
    out['alive_toggles'] = sum(1 for a, b in zip(alive, alive[1:]) if a != b)
    out['bit_always_off'] = bool(bits) and all(c == 0 for _, c, _ in bits)
    vf = out['v_fast']
    if vf:
        lim = SLOW_FRAC * vf
        t0 = out.get('t_bit', t_zone)
        run = None
        for t, v in speed:
            if t < t0:
                continue
            ok = v <= lim
            if ok and run is None:
                run = t
            if not ok:
                run = None
            if run is not None and t - run >= 0.5 and any(MOVING < w <= lim for tt, w in speed if run <= tt <= t):
                out['t_slow'] = run
                break
        if out.get('t_slow') is not None:
            seg = [p for p in pos if t_zone <= p[0] <= out['t_slow']]
            out['dist_mm'] = sum(math.dist(a[1:], b[1:]) for a, b in zip(seg, seg[1:]))
        slow = [v for t, v in speed if v > MOVING and out.get('t_slow') and t >= out['t_slow'] and
                any(s != 1 for tt, s in states if abs(tt - t) < 0.05)]
        out['v_slow'] = st.median(sorted(slow)[len(slow) // 2:]) if slow else None
    # release: last non-GREEN -> CAM_CLEAR back on -> robot fast again
    t_green = next((t for t, s in states if t > t_zone and s == 1 and all(ss == 1 for tt, ss in states if tt >= t)),
                   None)
    if t_green is not None:
        out['t_green'] = t_green
        out['t_bit_on'] = next((t for t, c, _ in bits if t >= t_green - 0.5 and c == 1), None)
        if vf and out['t_bit_on'] is not None:
            out['t_fast'] = next((t for t, v in speed if t >= out['t_bit_on'] and v >= 0.7 * vf), None)
    return out


def main():
    root = os.path.expanduser(sys.argv[1].rstrip('/'))
    trials = [analyse(t) for t in sorted(glob.glob(os.path.join(root, '[0-9][0-9]_*')))
              if os.path.exists(os.path.join(t, 'robot.csv')) and os.path.exists(os.path.join(t, 'trial.json'))]
    if not trials:
        sys.exit('no trials with robot data')

    def d(t, a, b):
        return None if t.get(a) is None or t.get(b) is None else 1000 * (t[b] - t[a])

    def fm(v, p=0):
        return '-' if v is None else f'{v:.{p}f}'
    hdr = ['Trial', 'Start', 'Zone', 'Normal speed [mm/s]', 'Slow speed [mm/s]', 'Zone -> PLC bit [ms]',
           'PLC bit -> slow [ms]', 'Zone -> slow [ms]', 'Travel until slow [mm]', 'Clear -> fast again [s]',
           'FAULT [s]']
    rows = []
    for i, t in enumerate(trials, 1):
        rel = (t['t_fast'] - t['t_green']) if t.get('t_fast') and t.get('t_green') else None
        t['d_bit'], t['d_slow'], t['d_total'] = d(t, 't_zone', 't_bit'), d(t, 't_bit', 't_slow'), d(t, 't_zone', 't_slow')
        rows.append([str(i) + ' ' + t['name'], t['start'][11:19], t.get('zone', 'none'), fm(t['v_fast']),
                     fm(t.get('v_slow')), fm(t['d_bit']), fm(t['d_slow']), fm(t['d_total']), fm(t.get('dist_mm')),
                     fm(rel, 1), fm(t.get('fault_s'), 1) + (' (before)' if t.get('fault_before') else '')])
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as fh:
        csv.writer(fh).writerows([hdr] + rows)
    lines = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)] + ['| ' + ' | '.join(r) + ' |' for r in rows]
    for key, lab, u in [('d_bit', 'zone change -> CAM_CLEAR off in the PLC', 'ms'),
                        ('d_slow', 'CAM_CLEAR off -> robot slow', 'ms'),
                        ('d_total', 'zone change -> robot slow', 'ms'),
                        ('dist_mm', 'tool travel from the zone change until slow', 'mm')]:
        v = [t[key] for t in trials if t.get(key) is not None]
        if v:
            lines.append(f'{lab}: mean {st.mean(v):.0f} {u}, min {min(v):.0f}, max {max(v):.0f} (n = {len(v)})')
    v = [t['v_fast'] for t in trials if t.get('v_fast')]
    w = [t['v_slow'] for t in trials if t.get('v_slow')]
    if v and w:
        lines.append(f'normal tool speed {st.mean(v):.0f} mm/s, slow {st.mean(w):.0f} mm/s '
                     f'(ratio {st.mean(w) / st.mean(v):.2f}; SpeedFactor 10/50 = 0.20)')
    for t in trials:
        if t.get('fault_before'):
            lines.append(f"Note {t['name']}: a perception FAULT before the person arrived also switched CAM_CLEAR "
                         f"off ({t['fault_s']:.1f} s FAULT in the trial); times are measured from the person (YELLOW).")
    if any(t.get('bit_always_off') for t in trials):
        lines.append('WARNING: CAM_CLEAR was 0 during a whole trial - is the laptop writing to the PLC '
                     '(real.launch.py plc_write:=true)?')
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # graph 1: speed timelines
    n = len(trials)
    cols = 2 if n > 1 else 1
    rws = (n + cols - 1) // cols
    fig, axs = plt.subplots(rws, cols, figsize=(13, 3.2 * rws + 0.6), squeeze=False, sharey=True)
    for ax, t in zip(axs.flat, trials):
        stt = t['states']
        for (t0, s0), (t1, _) in zip(stt, stt[1:]):
            ax.axvspan(t0, t1, color=ZC[s0], alpha=0.15, lw=0)
        ax.plot([p[0] for p in t['speed']], [p[1] for p in t['speed']], color=INK, lw=1.4, label='tool speed')
        if t['bits']:
            top = max([v for _, v in t['speed']] + [1]) * 1.1
            ax.step([b[0] for b in t['bits']], [b[1] * top for b in t['bits']], where='post', color='#2a78d6',
                    lw=1.2, alpha=0.8, label='CAM_CLEAR (PLC bit, high = clear)')
        for key, c, lab in (('t_zone', ZC[3], 'zone'), ('t_slow', '#2a78d6', 'slow')):
            if t.get(key) is not None:
                ax.axvline(t[key], color=c, lw=1.2, ls='--')
        ax.set_title(t['name'].replace('_', ' '), loc='left', fontweight='bold', fontsize=10, color=INK)
    for ax in axs.flat[n:]:
        ax.set_visible(False)
    for ax in axs[:, 0]:
        ax.set_ylabel('Tool speed [mm/s]')
    for ax in axs[-1, :]:
        ax.set_xlabel('Time in trial [s]')
    axs.flat[0].legend(frameon=False, fontsize=8.5, loc='upper right')
    fig.suptitle('Experiment 4 - robot tool speed per trial (background = zone state, dashed red = person '
                 'detected, dashed blue = robot slow)', x=0.02, ha='left', fontsize=11.5, color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_speed_timelines.png'), dpi=150)
    plt.close(fig)

    # graph 2: reaction chain stacked bars
    fig, ax = plt.subplots(figsize=(10, 4.6))
    x = list(range(1, n + 1))
    a = [max(0, t['d_bit'] or 0) for t in trials]
    b = [max(0, t['d_slow'] or 0) for t in trials]
    ax.bar(x, a, 0.6, color='#2a78d6', label='zone change -> PLC bit CAM_CLEAR off', zorder=3)
    ax.bar(x, b, 0.6, bottom=a, color='#eb6834', label='PLC bit -> robot slow', zorder=3, edgecolor='white',
           linewidth=2)
    for i, t in zip(x, trials):
        ax.text(i, (t['d_bit'] or 0) + (t['d_slow'] or 0) + 15,
                f"{fm(t['d_total'])} ms\n{fm(t.get('dist_mm'))} mm", ha='center', va='bottom', fontsize=8.5,
                color=INK)
    ax.set_xticks(x, [t['name'].replace('_t', '\nt') for t in trials], fontsize=8.5)
    ax.set_ylabel('Time [ms]')
    ax.set_ylim(0, max([p + q for p, q in zip(a, b)] + [100]) * 1.35)
    ax.grid(axis='x', visible=False)
    ax.legend(frameon=False, ncol=2, loc='upper center', bbox_to_anchor=(0.5, -0.2))
    ax.set_title('Experiment 4 - reaction time and tool travel until the robot is slow', loc='left',
                 fontweight='bold', color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_reaction_chain.png'), dpi=150)
    plt.close(fig)
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
