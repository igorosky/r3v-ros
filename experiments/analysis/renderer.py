#!/usr/bin/env python3
"""R1-R5 (performance part): tables in analysis/out, figures in r3v-docs/assets/wyniki."""

import re
import sys

import numpy as np

from common import (COLORS, INK2, JETSON, LAPTOP, budget_line, laptop_rover, ok, plt_setup,
                    read_csv, runs, save, stats, write_table)

SCENES = {'terrain': 'teren syntetyczny', 'gazebo-erc2026-res0.1': 'Gazebo',
          'oxford-keble-03-res0.1': 'Oxford', 'rover-20261121-235331-res0.1': 'Łazik'}
MODES = {'greedy': 'greedy meshing', 'mc': 'marching cubes'}
MACH = {'laptop': 'laptop', 'jetson': 'Jetson'}


def machine_dirs():
    return [('laptop', [LAPTOP, laptop_rover()]), ('jetson', [JETSON])]


def merged(dirs, stage):
    out = {}
    for d in dirs:
        if d:
            for name, ss in runs(d, stage).items():
                out.setdefault(name, []).extend(ss)
    return out


def col(summaries, column, skip_warmup=True):
    parts = []
    for s in summaries:
        c = read_csv(s.get('_csv'))
        if column not in c:
            continue
        v = c[column]
        if skip_warmup and 'warmup' in c:
            v = v[np.array([str(w).lower() != 'true' for w in c['warmup']])]
        parts.append(v)
    return np.concatenate(parts) if parts else np.array([])


def r1():
    rows = []
    for mach, dirs in machine_dirs():
        for name, ss in sorted(merged(dirs, 'R1').items()):
            m = re.match(r'^(.+)-(greedy|mc)-t(\d+)$', name)
            good = ok(ss)
            if not m or not good:
                continue
            t = stats([s['tesselate_ms'] for s in good])
            rows.append([mach, m.group(1), m.group(2), int(m.group(3)), len(good), t['median'],
                         float(np.median([s['triangles'] for s in good])),
                         float(np.median([s['chunks'] for s in good])),
                         float(np.median([s['upload_ms'] for s in good])),
                         float(np.median([s['groups'] for s in good]))])
    write_table('r1', ['machine', 'scene', 'mode', 'threads', 'reps', 'tesselate_ms',
                       'triangles', 'chunks', 'upload_ms', 'groups'], rows)
    return rows


def r2(plt):
    rows = []
    data = {}
    for mach, dirs in machine_dirs():
        for name, ss in sorted(merged(dirs, 'R2').items()):
            good = ok(ss)
            if not good:
                continue
            m = re.match(r'^(.+)-(greedy|mc)-k(\d+)$', name)
            r = re.match(r'^replay-(.+)-(greedy|mc)$', name)
            parts = {k: col(good, k) for k in ['update_ms', 'delta_ms', 'upload_ms', 'render_ms',
                                               'blocks', 'delta_triangles']}
            if not len(parts['update_ms']):
                continue
            total = parts['update_ms'] + parts['delta_ms'] + parts['upload_ms']
            st = stats(total)
            frame = stats(total + parts['render_ms'])
            if m:
                key = ('sweep', m.group(1), m.group(2), int(m.group(3)))
            elif r:
                key = ('replay', r.group(1), r.group(2), 0)
            else:
                continue
            data[(mach,) + key] = (st, frame)
            rows.append([mach, *key, len(good), float(np.median(parts['blocks'])),
                         float(np.median(parts['update_ms'])), float(np.median(parts['delta_ms'])),
                         float(np.median(parts['upload_ms'])), st['median'], st['p95'],
                         float(np.median(parts['render_ms'])), frame['median'], frame['p95'],
                         float(np.median(parts['delta_triangles']))])
    write_table('r2', ['machine', 'kind', 'scene', 'mode', 'blocks_per_frame', 'reps',
                       'blocks_median', 'update_ms', 'delta_ms', 'upload_ms', 'apply_median_ms',
                       'apply_p95_ms', 'render_ms', 'frame_median_ms', 'frame_p95_ms',
                       'delta_triangles'], rows)

    fig, axes = plt.subplots(1, 2, figsize=(6.4, 2.7), sharey=True)
    for ax, scene in zip(axes, ['terrain', 'gazebo-erc2026-res0.1']):
        i = 0
        for mode in ['greedy', 'mc']:
            for mach, ls, marker in [('laptop', '-', 'o'), ('jetson', (0, (3, 2)), 's')]:
                ks = [k for k in [10, 100, 1000, 10000, 100000]
                      if (mach, 'sweep', scene, mode, k) in data]
                if not ks:
                    continue
                color = COLORS[0] if mode == 'greedy' else COLORS[1]
                ax.plot(ks, [data[(mach, 'sweep', scene, mode, k)][1]['median'] for k in ks],
                        ls=ls, marker=marker, color=color,
                        mfc='white' if mach == 'jetson' else color,
                        label=f'{MODES[mode]}, {MACH[mach]}')
                i += 1
        ax.set_xscale('log')
        ax.set_yscale('log')
        ax.set_title(SCENES[scene])
        ax.set_xlabel('zmienione bloki 4x4x2 na klatkę')
        budget_line(ax, 1000 / 15, '66 ms (15 Hz)')
    axes[0].set_ylabel('aktualizacja + render [ms] (mediana)')
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.1))
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    save(fig, 'r2_aktualizacje')
    return rows


def r3(plt):
    rows = []
    data = {}
    parts = ['prepare_ms', 'wait_ms', 'copy_ms', 'submit_ms']
    for mach, dirs in machine_dirs():
        for name, ss in sorted(merged(dirs, 'R3').items()):
            m = re.match(r'^(.+)-(greedy|mc)-(\d+)x(\d+)$', name)
            good = ok(ss)
            if not m or not good:
                continue
            total = stats(col(good, 'render_ms'))
            med = {p: float(np.median(col(good, p))) for p in parts}
            key = (mach, m.group(1), m.group(2), int(m.group(3)), int(m.group(4)))
            data[key] = (total, med)
            rows.append([*key, len(good), total['median'], total['p95'],
                         *[med[p] for p in parts]])
    write_table('r3', ['machine', 'scene', 'mode', 'width', 'height', 'reps', 'render_median_ms',
                       'render_p95_ms', *parts], rows)

    sizes = [(640, 360), (720, 480), (960, 540), (1280, 720), (1600, 900), (1920, 1080)]
    fig, axes = plt.subplots(1, 2, figsize=(6.4, 2.8), sharey=True)
    labels = {'prepare_ms': 'przygotowanie', 'wait_ms': 'czekanie na GPU',
              'copy_ms': 'kopiowanie obrazu', 'submit_ms': 'wysłanie poleceń'}
    for ax, mach in zip(axes, ['laptop', 'jetson']):
        x = np.arange(len(sizes))
        bottom = np.zeros(len(sizes))
        for i, p in enumerate(parts):
            vals = np.array([data.get((mach, 'gazebo-erc2026-res0.1', 'greedy', w, h),
                                      (None, {p: np.nan}))[1][p] for w, h in sizes])
            ax.bar(x, vals, bottom=bottom, color=COLORS[i], width=0.7, label=labels[p],
                   edgecolor='white', linewidth=0.8)
            bottom += np.nan_to_num(vals)
        ax.set_xticks(x)
        ax.set_xticklabels([f'{w}x{h}' for w, h in sizes], rotation=30, ha='right')
        ax.set_title(f'{MACH[mach]}, Gazebo, greedy meshing')
        ax.grid(axis='x', visible=False)
    axes[0].set_ylabel('czas render() [ms] (mediany części)')
    handles, lab = axes[0].get_legend_handles_labels()
    fig.legend(handles, lab, loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.1))
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    save(fig, 'r3_rozdzielczosc')
    return rows


def r4():
    rows = []
    for mach, dirs in machine_dirs():
        for name, ss in sorted(merged(dirs, 'R4').items()):
            m = re.match(r'^(.+)-(greedy|mc)-d(\d+)-cull(on|off)$', name)
            good = ok(ss)
            if not m or not good:
                continue
            t = stats(col(good, 'render_ms'))
            drawn = col(good, 'drawn_chunks')
            total = col(good, 'total_chunks')
            rows.append([mach, m.group(1), m.group(2), int(m.group(3)), m.group(4), len(good),
                         t['median'], t['p95'], float(np.median(drawn)), float(np.median(total)),
                         float(np.median(good[0].get('triangles', 0)))])
    write_table('r4', ['machine', 'scene', 'mode', 'distance', 'culling', 'reps', 'render_ms',
                       'p95_ms', 'drawn_chunks', 'total_chunks', 'triangles'], rows)
    # Speedup table culling on vs off
    sp = []
    idx = {(r[0], r[1], r[2], r[3], r[4]): r for r in rows}
    for (mach, scene, mode, d, c), r in sorted(idx.items()):
        if c != 'on':
            continue
        off = idx.get((mach, scene, mode, d, 'off'))
        if off:
            sp.append([mach, scene, mode, d, r[9] and r[8] / r[9], off[6], r[6],
                       off[6] / r[6] if r[6] else np.nan])
    write_table('r4_speedup', ['machine', 'scene', 'mode', 'distance', 'drawn_fraction',
                               'off_ms', 'on_ms', 'speedup'], sp)
    return rows


def r5():
    rows = []
    for mach, dirs in machine_dirs():
        for name, ss in sorted(merged(dirs, 'R5').items()):
            good = ok(ss)
            if not good:
                continue
            t = stats(col(good, 'render_ms'))
            rows.append([mach, name.replace('terrain-', ''), len(good),
                         good[0].get('robot_triangles', 0), t['median'], t['p95']])
    write_table('r5', ['machine', 'robot', 'reps', 'robot_triangles', 'render_ms', 'p95_ms'],
                rows)
    return rows


def main():
    plt = plt_setup()
    which = sys.argv[1:] or ['r1', 'r2', 'r3', 'r4', 'r5']
    if 'r1' in which:
        r1()
    if 'r2' in which:
        r2(plt)
    if 'r3' in which:
        r3(plt)
    if 'r4' in which:
        r4()
    if 'r5' in which:
        r5()


if __name__ == '__main__':
    main()
