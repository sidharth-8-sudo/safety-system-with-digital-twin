#!/usr/bin/env python3
"""Rebuild the terminal readings of an experiment from its saved data and render them as terminal-style images.

Usage: python3 exp_terminal_log.py ~/scara_experiments/exp6_<date>
Writes <folder>/terminal_readings.txt and <folder>/terminal_readings_NN.png. The values come from the recorded
CSV/JSON files of each trial (the same numbers the recorder printed live), plus the analysis summary.
"""
import csv
import glob
import json
import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

STATE_NAME = {0: 'FAULT', 1: 'GREEN', 2: 'YELLOW', 3: 'RED'}
COLOURS = {'GREEN': (98, 214, 112), 'YELLOW': (240, 205, 70), 'RED': (240, 90, 80), 'FAULT': (200, 120, 230)}
BG, FG, DIM = (30, 30, 36), (225, 225, 225), (140, 160, 200)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'
LINES_PER_PAGE = 46


def summary(folder):
    det = list(csv.DictReader(open(os.path.join(folder, 'detections.csv'))))
    st = list(csv.DictReader(open(os.path.join(folder, 'state.csv'))))
    pers = [d for d in det if d['label'] == 'person']
    far = max((float(d['centroid_dist_base']) for d in pers), default=None)
    first = {}
    for r in st:
        s = STATE_NAME.get(int(r['state']))
        if s in ('YELLOW', 'RED') and s not in first:
            first[s] = float(r['min_dist_arm'])
    head = (f'person detected in {len(pers)} frames; seen out to {far:.2f} m from the base'
            if far else 'NO person detected')
    return head, first


def trial_lines(folder, n):
    meta = json.load(open(os.path.join(folder, 'trial.json')))
    head, first = summary(folder)
    out = ['=' * 78,
           f" Trial {meta.get('trial_index', '?')}/{n}:  {meta['name'].upper()}   (started {meta.get('start', '?')})",
           f" {meta.get('instruction', '')}",
           f" RECORDING ... {meta.get('duration_s', 0):.1f} s",
           ' zone changes:   time    zone     closest distance to the arm']
    for t, s, d in meta.get('state_changes', []):
        out.append(f'               {t:6.2f} s  {s:<7}  ' + (f'{d:.2f} m' if d >= 0 else '-  (nobody seen)'))
    out.append(' saved: ' + head)
    if first:
        out.append('        ' + ', '.join(f'{k} at {v:.2f} m from the arm' for k, v in first.items()))
    return out


def aligned(lines):
    """Turn the markdown table of the analysis into fixed-width columns."""
    rows = [[c.strip() for c in s.strip('|').split('|')] for s in lines if s.startswith('|') and '---' not in s]
    if not rows:
        return lines
    rows[0] = [c.replace(' [m from base]', ' [m]').replace(' [m from arm]', ' [m]') for c in rows[0]]
    w = [max(len(r[i]) for r in rows) for i in range(len(rows[0]))]
    fmt = lambda r: ' ' + '  '.join(c.ljust(w[i]) for i, c in enumerate(r))
    table = [fmt(rows[0]), ' ' + '-' * (sum(w) + 2 * (len(w) - 1))] + [fmt(r) for r in rows[1:]]
    out, done = [], False
    for s in lines:
        if s.startswith('|'):
            if not done:
                out += table + ['  (first detection from the robot base; YELLOW/RED distances from the arm)']
                done = True
        else:
            out.append(s)
    return out


def render(lines, path, title):
    font = ImageFont.truetype(FONT, 15)
    cw, lh = font.getbbox('M')[2], 20
    width = max(80, max(len(s) for s in lines) + 2) * cw + 24
    img = Image.new('RGB', (width, 34 + lh * len(lines) + 16), BG)
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, width, 26], fill=(52, 52, 60))
    for i, c in enumerate([(237, 94, 84), (240, 190, 60), (98, 200, 90)]):
        d.ellipse([10 + i * 20, 7, 22 + i * 20, 19], fill=c)
    d.text((80, 5), title, font=font, fill=(200, 200, 200))
    for i, s in enumerate(lines):
        y, x = 34 + i * lh, 12
        col = DIM if s.startswith(('=', ' Trial', '|')) else FG
        # colour zone words
        for word in s.split(' '):
            w = word.strip('.,:;()')
            c = COLOURS.get(w, col)
            d.text((x, y), word, font=font, fill=c)
            x += (len(word) + 1) * cw
    img.save(path)


def main():
    root = os.path.expanduser(sys.argv[1].rstrip('/'))
    trials = sorted(t for t in glob.glob(os.path.join(root, '[0-9][0-9]_*')) if os.path.isdir(t))
    exp = os.path.basename(root)
    lines = [f'$ ./run_exp6.sh      ({exp}, readings rebuilt from the recorded data)',
             f'Experiment {exp.split("_")[0][3:]} - {len(trials)} trials. Evidence goes to {root}']
    for t in trials:
        lines += trial_lines(t, len(trials))
    an = subprocess.run([sys.executable, os.path.join(os.path.dirname(__file__), 'exp6_analyze.py'), root],
                        capture_output=True, text=True)
    lines += ['', '$ python3 exp6_analyze.py ' + root] + aligned(an.stdout.rstrip().splitlines())
    open(os.path.join(root, 'terminal_readings.txt'), 'w').write('\n'.join(lines) + '\n')
    for old in glob.glob(os.path.join(root, 'terminal_readings_*.png')):
        os.remove(old)
    # page break only between trial blocks
    pages, cur = [], []
    for s in lines:
        if s.startswith('=' * 10) and len(cur) > LINES_PER_PAGE - 14 or len(cur) >= LINES_PER_PAGE + 10:
            pages.append(cur)
            cur = []
        cur.append(s)
    pages.append(cur)
    for i, p in enumerate(pages, 1):
        render(p, os.path.join(root, f'terminal_readings_{i:02d}.png'), f'Experiment terminal - page {i}/{len(pages)}')
    print(f'{len(pages)} images + terminal_readings.txt written to {root}')


if __name__ == '__main__':
    main()
