#!/usr/bin/env python3
"""Experiment 10 (RViz vs real robot): table and graphs from readings.csv.

Usage: python3 exp10_analyze.py ~/scara_experiments/exp10_<date>
Writes graph_top_view.png, graph_position_error.png, graph_joint_error.png, results.csv, results.md.
"""
import csv
import math
import os
import statistics as st
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

INK, MUTED, GRID = '#1f1f1e', '#6b6a64', '#e4e3de'
C_RC, C_RV, C_PLC = '#1f1f1e', '#2a78d6', '#eb6834'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK, 'xtick.color': MUTED,
                     'ytick.color': MUTED, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True})
L1, L2 = 325.0, 275.0


def f(x):
    return float(x) if x not in ('', None) else None


def main():
    root = os.path.expanduser(sys.argv[1].rstrip('/'))
    rows = list(csv.DictReader(open(os.path.join(root, 'readings.csv'))))
    if not rows:
        sys.exit('no readings')
    for r in rows:
        for k in list(r):
            if k not in ('pose', 'time', 'label'):
                r[k] = f(r[k])
    n = len(rows)

    # ---- graph 1: top view, RC+ vs RViz tool point, with the arm drawn from the ROS joints
    fig, ax = plt.subplots(figsize=(8, 7.6))
    ax.add_patch(plt.Circle((0, 0), L1 + L2, fill=False, ls=':', color=MUTED, lw=1))
    for r in rows:
        t1, t2 = math.radians(r['ros_j1']), math.radians(r['ros_j2'])
        ex, ey = L1 * math.cos(t1), L1 * math.sin(t1)
        wx, wy = ex + L2 * math.cos(t1 + t2), ey + L2 * math.sin(t1 + t2)
        ax.plot([0, ex, wx], [0, ey, wy], color='#b9c7d8', lw=5, solid_capstyle='round', zorder=1)
        if r['rviz_tool_x'] is not None:
            ax.plot([wx, r['rviz_tool_x']], [wy, r['rviz_tool_y']], color='#b9c7d8', lw=2, zorder=1)
    ax.scatter([r['rc_x'] for r in rows], [r['rc_y'] for r in rows], s=140, facecolor='none', edgecolor=C_RC,
               linewidth=1.8, label='Real robot (RC+ display)', zorder=3)
    ax.scatter([r['rviz_tool_x'] for r in rows], [r['rviz_tool_y'] for r in rows], s=34, color=C_RV,
               label='RViz model tool point', zorder=4)
    for r in rows:
        ax.annotate(f"{r['pose']}", (r['rc_x'], r['rc_y']), xytext=(9, 7), textcoords='offset points', fontsize=9,
                    color=INK)
    ax.plot(0, 0, 's', color=MUTED, ms=9)
    ax.set_aspect('equal')
    ax.set_xlim(-650, 650)
    ax.set_ylim(-650, 650)
    ax.set_xlabel('Robot X [mm]   (+X = right)')
    ax.set_ylabel('Robot Y [mm]   (+Y = front / walkway)')
    ax.legend(frameon=False, loc='upper center', bbox_to_anchor=(0.5, -0.09), ncol=2)
    ax.set_title(f'Experiment 10 - robot positions, real (RC+) vs RViz ({n} poses)\n'
                 'grey = arm as drawn from the ROS joints, dotted = max reach 600 mm', loc='left', color=INK,
                 fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_top_view.png'), dpi=150)
    plt.close(fig)

    # ---- graph 2: position error per pose
    x = list(range(1, n + 1))
    fig, ax = plt.subplots(figsize=(10, 4.4))
    w = 0.38
    e_plc = [r['err_plc_xy_mm'] or 0 for r in rows]
    e_rv = [r['err_rviz_xy_mm'] or 0 for r in rows]
    ax.bar([i - w / 2 - 0.01 for i in x], e_plc, w, color=C_PLC, label='PLC value vs RC+', zorder=3)
    ax.bar([i + w / 2 + 0.01 for i in x], e_rv, w, color=C_RV, label='RViz model vs RC+', zorder=3)
    for i, v in zip(x, e_rv):
        ax.text(i + w / 2, v, f'{v:.2f}', ha='center', va='bottom', fontsize=8.5, color=INK)
    ax.set_xticks(x, [f"{r['pose']}\n{r['label'][:14]}" for r in rows], fontsize=8.5)
    ax.set_ylabel('Horizontal position error [mm]')
    ax.set_ylim(0, max(1.0, max(e_plc + e_rv) * 1.3))
    ax.grid(axis='x', visible=False)
    ax.legend(frameon=False, ncol=2, loc='upper center', bbox_to_anchor=(0.5, -0.22))
    ax.set_title('Experiment 10 - tool point position error per pose', loc='left', fontweight='bold', color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(root, 'graph_position_error.png'), dpi=150)
    plt.close(fig)

    # ---- graph 3: joint error per pose
    jr = [r for r in rows if r['err_j1'] is not None]
    if jr:
        fig, axs = plt.subplots(1, 2, figsize=(11, 4.2), gridspec_kw={'width_ratios': [3, 1]})
        cols = ['#2a78d6', '#eb6834', '#3a9d4f']
        xs = list(range(1, len(jr) + 1))
        for k, (key, lab) in enumerate([('err_j1', 'J1'), ('err_j2', 'J2'), ('err_j4', 'J4')]):
            axs[0].bar([i + (k - 1) * 0.26 for i in xs], [abs(r[key]) for r in jr], 0.24, color=cols[k], label=lab,
                       zorder=3)
        axs[0].set_xticks(xs, [r['pose'] for r in jr])
        axs[0].set_xlabel('Pose')
        axs[0].set_ylabel('|RViz - RC+| [deg]')
        axs[0].legend(frameon=False, ncol=3, loc='upper left')
        axs[0].set_title('Rotary joints', loc='left', fontweight='bold', color=INK)
        axs[1].bar(xs, [abs(r['err_j3_mm']) for r in jr], 0.6, color='#7a5cc4', zorder=3)
        axs[1].set_xticks(xs, [r['pose'] for r in jr])
        axs[1].set_xlabel('Pose')
        axs[1].set_ylabel('|RViz - RC+| [mm]')
        axs[1].set_title('J3 (Z)', loc='left', fontweight='bold', color=INK)
        for a in axs:
            a.grid(axis='x', visible=False)
        fig.suptitle('Experiment 10 - joint angle difference, RViz model vs RC+ joint display', x=0.02, ha='left',
                     fontsize=12, color=INK)
        fig.tight_layout()
        fig.savefig(os.path.join(root, 'graph_joint_error.png'), dpi=150)
        plt.close(fig)

    # ---- table
    hdr = ['Pose', 'Name', 'RC+ X', 'RC+ Y', 'RC+ Z', 'RC+ U', 'RViz X', 'RViz Y', 'Err PLC [mm]', 'Err RViz [mm]',
           'dJ1 [deg]', 'dJ2 [deg]', 'dJ3 [mm]', 'dJ4 [deg]']

    def fm(v, p=2):
        return '-' if v is None else f'{v:.{p}f}'
    tab = [[r['pose'], r['label'], fm(r['rc_x'], 1), fm(r['rc_y'], 1), fm(r['rc_z'], 1), fm(r['rc_u'], 1),
            fm(r['rviz_tool_x'], 1), fm(r['rviz_tool_y'], 1), fm(r['err_plc_xy_mm']), fm(r['err_rviz_xy_mm']),
            fm(r['err_j1'], 3), fm(r['err_j2'], 3), fm(r['err_j3_mm'], 3), fm(r['err_j4'], 3)] for r in rows]
    with open(os.path.join(root, 'results.csv'), 'w', newline='') as fh:
        csv.writer(fh).writerows([hdr] + tab)
    lines = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)] + ['| ' + ' | '.join(t) + ' |' for t in tab]
    ev = [r['err_rviz_xy_mm'] for r in rows if r['err_rviz_xy_mm'] is not None]
    lines.append(f'\nRViz vs RC+ tool position: mean {st.mean(ev):.2f} mm, max {max(ev):.2f} mm (n = {len(ev)})')
    if jr:
        for key, lab, u in [('err_j1', 'J1', 'deg'), ('err_j2', 'J2', 'deg'), ('err_j3_mm', 'J3', 'mm'),
                            ('err_j4', 'J4', 'deg')]:
            v = [abs(r[key]) for r in jr]
            lines.append(f'{lab}: mean |error| {st.mean(v):.3f} {u}, max {max(v):.3f} {u} (n = {len(v)})')
    open(os.path.join(root, 'results.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print(f'graphs and results written to {root}')


if __name__ == '__main__':
    main()
