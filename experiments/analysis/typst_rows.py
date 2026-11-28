#!/usr/bin/env python3
"""Table rows for r3v-docs/sections/wyniki.typ from analysis/out/*.csv, so
the numbers are not copied by hand. Prints typst; paste where needed."""

import csv
import math
import os
import sys

from common import OUT


def load(name):
    path = os.path.join(OUT, name + '.csv')
    return list(csv.DictReader(open(path))) if os.path.exists(path) else []


def num(x, digits=3):
    """Polish decimal comma, `digits` significant digits."""
    try:
        v = float(x)
    except (TypeError, ValueError):
        return str(x)
    if math.isnan(v):
        return '-'
    if v == 0:
        return '0'
    mag = math.floor(math.log10(abs(v)))
    decimals = max(0, digits - 1 - mag)
    s = f'{v:.{decimals}f}'
    if '.' in s:
        s = s.rstrip('0').rstrip('.')
    return s.replace('.', ',')


def fx(x, d):
    """Fixed decimals, Polish comma."""
    return f'{float(x):.{d}f}'.replace('.', ',')


def pct(x, digits=2):
    return num(float(x) * 100, digits) + '~%'


SET = {'gazebo-erc2026': 'Gazebo', 'rover-20261121-235331': 'łazik',
       'oxford-keble-03': 'Oxford'}
MACH = {'laptop': 'laptop', 'jetson': 'Jetson'}


def s1():
    rows = load('s1')
    out = []
    for s in ['gazebo-erc2026', 'rover-20261121-235331']:
        for mach in ['laptop', 'jetson']:
            for r in rows:
                if r['set'] != s or r['machine'] != mach or r['mode'] != 'greedy':
                    continue
                rss = float(r['rss_max_mib'])
                rss_s = f'{num(rss / 1024, 2)}~GiB' if rss > 1024 else f'{num(rss, 3)}~MiB'
                out.append(
                    f"[{SET[s]}, {MACH[mach]}], [{r['width']}x{r['height']}], "
                    f"[{num(r['add_points_median_ms'], 2)} / {num(r['add_points_p95_ms'], 2)}], "
                    f"[{num(r['frame_median_ms'], 2)} / {num(r['frame_p95_ms'], 3)}], "
                    f"[{num(r['published_fps'], 3)}], "
                    f"[{num(r['node_latency_median_ms'], 3)} / {num(r['node_latency_p95_ms'], 3)}], "
                    f"[{num(r['cpu_percent_one_core'], 3)}~%], [{rss_s}],")
    return out


def v6():
    vanish = {r['config']: r for r in load('v6_vanish')}
    quality = {}
    for r in load('quality'):
        if r['group'] == 'V6':
            name = r['name']
            for s in ['gazebo-erc2026-gt-', 'oxford-keble-03-']:
                if name.startswith(s):
                    quality[(s, name[len(s):])] = r
    label = {'default': 'domyślne', 'target1': 'mnożnik trafienia 1', 'target4': 'mnożnik trafienia 4',
             'target8': 'mnożnik trafienia 8', 'hit0': 'mnożnik przejścia 0',
             'hit2': 'mnożnik przejścia 2', 'hit4': 'mnożnik przejścia 4',
             'construct1': 'próg budowy 1', 'construct4': 'próg budowy 4',
             'construct8': 'próg budowy 8', 'destroy1': 'próg usunięcia 1',
             'max-value5': '`max_value` 5', 'max-value20': '`max_value` 20',
             'max-value64': '`max_value` 64', 'noise0.01': 'szum 1~cm', 'noise0.02': 'szum 2~cm',
             'noise0.05': 'szum 5~cm', 'noise0.1': 'szum 10~cm'}
    out = []
    for key, text in label.items():
        v = vanish.get(key, {})
        g = quality.get(('gazebo-erc2026-gt-', key))
        o = quality.get(('oxford-keble-03-', key))
        half = v.get('frames_to_half', '')
        zero = v.get('frames_to_zero', '')
        half = 'nigdy' if half in ('', 'nan') else num(half, 2)
        zero = 'nigdy' if zero in ('', 'nan') else num(zero, 2)
        f1 = f"{fx(g['f10'], 2) if g else '-'} / {fx(o['f10'], 2) if o else '-'}"
        out.append(f'[{text}], [{half}], [{zero}], [{f1}],')
    return out


def quality(group):
    out = []
    for r in load('quality'):
        if r['group'] != group:
            continue
        out.append(f"[{r['name']}], [{num(float(r['acc_median_m']) * 100, 2)}], "
                   f"[{num(float(r['comp_median_m']) * 100, 2)}], [{pct(r['p5'])}], "
                   f"[{pct(r['r5'])}], [{num(r['f5'], 2)}], [{pct(r['p10'])}], "
                   f"[{pct(r['r10'])}], [{num(r['f10'], 2)}],")
    return out


def v4_rover():
    out = []
    for r in load('v4'):
        if not r['set'].startswith('rover'):
            continue
        mib = float(r['gpu_bytes']) / 2**20 if r['gpu_bytes'] not in ('', 'nan') else float('nan')
        if r['status'].strip() != 'ok':
            out.append(f"[łazik], [{num(r['res'], 2)}~m], [{r['entries']}], [{num(mib, 4)}~MiB], "
                       f"[-], [nie dało się utworzyć],")
            continue
        out.append(f"[łazik], [{num(r['res'], 2)}~m], [{r['entries']}], [{num(mib, 4)}~MiB], "
                   f"[{pct(r['max_load'], 2)}], [{pct(r['missing_frac_end'], 2)}],")
    return out


if __name__ == '__main__':
    which = sys.argv[1:] or ['s1', 'v6', 'v4']
    for w in which:
        print(f'// {w}')
        fn = {'s1': s1, 'v6': v6, 'v4': v4_rover}.get(w)
        rows = fn() if fn else quality(w)
        print('\n'.join('    ' + r for r in rows))
