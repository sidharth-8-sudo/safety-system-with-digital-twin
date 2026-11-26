#!/usr/bin/env python3
"""Experiment 1 (detection distance accuracy): graphs and results table from readings.csv.

Usage: python3 exp1_analyze.py ~/scara_experiments/exp1_<date>
Writes graph_measured_vs_actual.png, graph_error_by_distance.png, graph_detection_rate.png, results.md/.csv.
"""
import csv
import os
import statistics as st
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

COND = {'aside': ('Arm turned aside (clear view)', '#2a78d6', 'o'),
        'in_front': ('Arm in front of the person', '#eb6834', 's')}
INK, MUTED, GRID = '#1f1f1e', '#6b6a64', '#e4e3de'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True})


def load(root):
    data = defaultdict(lambda: defaultdict(list))  # cond -> mark -> rows
    for r in csv.DictReader(open(os.path.join(root, 'readings.csv'))):
        data[r.get('arm') or 'in_front'][float(r['mark_m'])].append(r)
    return data


def f(x):
    return float(x) if x not in ('', None) else None


def summarise(data):
    out = []
    for cond in ('aside', 'in_front'):
        for mark in sorted(data[cond]):
            rows = data[cond][mark]
            frames = sum(int(r['frames']) for r in rows)
            det = sum(min(int(r['detected']), int(r['frames'])) for r in rows)
            cl = [f(r['closest_median_m']) for r in rows if f(r['closest_median_m']) is not None]
            ce = [f(r['centre_median_m']) for r in rows if f(r['centre_median_m']) is not None]
            out.append(dict(cond=cond, mark=mark, trials=len(rows), rate=100 * det / max(frames, 1),
                            closest=st.mean(cl) if cl else None, closest_err=[c - mark for c in cl],
                            centre=st.mean(ce) if ce else None, centre_err=[c - mark for c in ce]))
    return out


def main():
    root = os.path.expanduser(sys.argv[1].rstrip('/'))
    data = load(root)
    res = summarise(data)

    # 1) measured vs actual, two panels
    fig, axs = plt.subplots(1, 2, figsize=(11, 5), sharey=True)
    for ax, key, title in [(axs[0], 'centre_err', 'Body centre'), (axs[1], 'closest_err', 'Closest body point')]:
        ax.plot([0.5, 2.75], [0.5, 2.75], color=MUTED, lw=1.2, ls='--', label='perfect (measured = tape)')
        for k, (cond, (lab, col, mk)) in enumerate(COND.items()):
            xs, ys = [], []
            for r in res:
                if r['cond'] == cond:
                    for e in r[key]:
                        xs.append(r['mark'] + (k - 0.5) * 0.05)
                        ys.append(r['mark'] + e)
            ax.scatter(xs, ys, s=42, color=col, marker=mk, edgecolor='white', linewidth=1.2, label=lab, zorder=4 - k)
        ax.set_title(title, color=INK, loc='left', fontweight='bold')
        ax.set_xlabel('Tape-measured distance from the robot base [m]')
        ax.set_xlim(0.5, 2.75)
        ax.set_ylim(0.4, 2.85)
    axs[0].set_ylabel('Distance measured by the camera system [m]')
    axs[0].legend(frameon=False, loc='upper left')
    fig.suptitle('Experiment 1 - measured vs actual distance (each point = one 5 s trial)', x=0.06, ha='left',
                 color=INK, fontsize=12)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_measured_vs_actual.png'), dpi=150)
    plt.close(fig)

    # 2) error per mark (mean, min-max)
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.6), sharey=True)
    for ax, key, title in [(axs[0], 'centre_err', 'Body centre'), (axs[1], 'closest_err', 'Closest body point')]:
        ax.axhline(0, color=MUTED, lw=1.2)
        ax.axhspan(-0.1, 0.1, color='#f1f0ec', zorder=0)
        for k, (cond, (lab, col, mk)) in enumerate(COND.items()):
            rs = [r for r in res if r['cond'] == cond and r[key]]
            x = [r['mark'] + (k - 0.5) * 0.04 for r in rs]
            m = [st.mean(r[key]) for r in rs]
            lo = [m[i] - min(r[key]) for i, r in enumerate(rs)]
            hi = [max(r[key]) - m[i] for i, r in enumerate(rs)]
            ax.errorbar(x, m, yerr=[lo, hi], fmt=mk, color=col, ms=7, mec='white', mew=1.5, elinewidth=2,
                        capsize=0, label=lab, zorder=3)
            ax.plot(x, m, color=col, lw=1.2, alpha=0.6)
        ax.set_title(title, color=INK, loc='left', fontweight='bold')
        ax.set_xlabel('Tape-measured distance from the robot base [m]')
        ax.text(0.62, 0.092, '±0.10 m band', ha='left', va='top', color=MUTED, fontsize=9)
    axs[0].set_ylabel('Error = measured - tape [m]\n(+ = person reported further away)')
    axs[1].legend(frameon=False, loc='lower left')
    fig.suptitle('Experiment 1 - distance error per mark (marker = mean of trials, bar = min to max)', x=0.06,
                 ha='left', color=INK, fontsize=12)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_error_by_distance.png'), dpi=150)
    plt.close(fig)

    # 3) detection rate per mark, grouped bars
    marks = sorted({r['mark'] for r in res})
    fig, ax = plt.subplots(figsize=(9, 4.9))
    w = 0.38
    for k, (cond, (lab, col, _)) in enumerate(COND.items()):
        vals = {r['mark']: r['rate'] for r in res if r['cond'] == cond}
        xs = [i + (k - 0.5) * (w + 0.02) for i in range(len(marks))]
        bars = ax.bar(xs, [vals.get(m, 0) for m in marks], width=w, color=col, label=lab, zorder=3)
        for b, m in zip(bars, marks):
            if m in vals and vals[m] < 95:
                ax.text(b.get_x() + w / 2, vals[m] + 1.5, f'{vals[m]:.0f} %', ha='center', fontsize=8.5, color=INK)
    ax.set_xticks(range(len(marks)), [f'{m:g} m' for m in marks])
    ax.set_ylim(0, 118)
    ax.set_ylabel('Frames with the person detected [%]')
    ax.set_xlabel('Tape-measured distance from the robot base')
    ax.grid(axis='x', visible=False)
    ax.legend(frameon=False, loc='upper center', ncol=2, bbox_to_anchor=(0.5, -0.16))
    ax.set_title('Experiment 1 - detection rate per distance', color=INK, loc='left', fontweight='bold')
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_detection_rate.png'), dpi=150)
    plt.close(fig)

    # table
    def fm(v):
        return '-' if v is None else f'{v:.2f}'

    def fe(es):
        return '-' if not es else f'{st.mean(es):+.2f} ({min(es):+.2f} .. {max(es):+.2f})'
    lines = ['| Arm | Mark [m] | Trials | Detected | Body centre [m] | Centre error [m] | Closest point [m] | '
             'Closest error [m] |', '|---|---|---|---|---|---|---|---|']
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as fh:
        w_ = csv.writer(fh)
        w_.writerow(['arm', 'mark_m', 'trials', 'detection_pct', 'centre_mean_m', 'centre_err_mean_m',
                     'closest_mean_m', 'closest_err_mean_m'])
        for r in res:
            lines.append(f"| {r['cond']} | {r['mark']:g} | {r['trials']} | {r['rate']:.0f} % | {fm(r['centre'])} | "
                         f"{fe(r['centre_err'])} | {fm(r['closest'])} | {fe(r['closest_err'])} |")
            w_.writerow([r['cond'], r['mark'], r['trials'], f"{r['rate']:.0f}", fm(r['centre']),
                         f"{st.mean(r['centre_err']):+.3f}" if r['centre_err'] else '', fm(r['closest']),
                         f"{st.mean(r['closest_err']):+.3f}" if r['closest_err'] else ''])
    for cond in COND:
        for key, name in [('centre_err', 'body centre'), ('closest_err', 'closest point')]:
            es = [e for r in res if r['cond'] == cond and r['mark'] >= 1.25 for e in r[key]]
            if es:
                lines.append(f'\n{cond}, {name}, marks 1.25-2.5 m: mean error {st.mean(es):+.3f} m, '
                             f'mean |error| {st.mean(abs(e) for e in es):.3f} m, n = {len(es)}')
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
