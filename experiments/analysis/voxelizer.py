#!/usr/bin/env python3
"""V1-V7 (performance part): tables in analysis/out, figures in r3v-docs/assets/wyniki."""

import os
import re
import sys

import numpy as np

from common import (COLORS, INK2, JETSON, LAPTOP, budget_line, laptop_rover, ok, plt_setup,
                    pooled, read_csv, runs, save, stats, write_table)

IMPLS = {'st': 'SingleThreaded', 'mt': 'MultiThreaded', 'wgpu': 'WgpuAccelerated'}
IMPL_COLOR = {'st': COLORS[0], 'mt': COLORS[1], 'wgpu': COLORS[2]}
SETS = {'gazebo-erc2026': 'Gazebo', 'oxford-keble-03': 'Oxford', 'rover-20261121-235331': 'Łazik'}


def machine_dirs():
    """(machine, result dirs): the laptop has two runs (Gazebo/Oxford and the rover)."""
    return [('laptop', [LAPTOP, laptop_rover()]), ('jetson', [JETSON])]


def merged(dirs, stage):
    out = {}
    for d in dirs:
        if d:
            for name, ss in runs(d, stage).items():
                out.setdefault(name, []).extend(ss)
    return out


# ---------------------------------------------------------------------------

def v1(plt):
    rows = []
    synth = {}
    real = {}
    for mach, dirs in machine_dirs():
        r = merged(dirs, 'V1')
        for name, ss in r.items():
            good = ok(ss)
            st = stats(pooled(good))
            digests = sorted({s.get('digest') for s in good})
            m = re.match(r'^(room|cone)-p(\d+)-r(\d+)-(st|mt|wgpu)$', name)
            pts = np.nanmedian([s.get('points', np.nan) for s in good]) if good else np.nan
            rows.append([mach, name, len(ss), len(good), st['median'], st['p95'],
                         st['median'] and pts / st['median'] * 1000 if good else np.nan,
                         ' '.join(digests)])
            if m:
                synth[(mach, m.group(1), int(m.group(2)), int(m.group(3)), m.group(4))] = (
                    st, len(good) == len(ss))
            else:
                m = re.match(r'^(.+)-(r3v|rover)-(st|mt|wgpu)$', name)
                if m:
                    real[(mach, m.group(1), m.group(2), m.group(3))] = (st, digests)
    write_table('v1', ['machine', 'run', 'reps', 'ok', 'median_ms', 'p95_ms', 'points_per_s',
                       'digests'], sorted(rows))

    # Digest agreement of the real recordings: does wgpu give the mt/st result?
    agree = []
    for (mach, s, cfg, impl), (st, dig) in sorted(real.items()):
        if impl == 'wgpu':
            ref = real.get((mach, s, cfg, 'mt'))
            agree.append([mach, s, cfg, ' '.join(dig), ' '.join(ref[1]) if ref else '',
                          bool(ref and dig == ref[1])])
    write_table('v1_digests', ['machine', 'set', 'config', 'wgpu', 'mt', 'equal'], agree)

    # Figure: synthetic room, time per frame against points, one panel per range
    fig, axes = plt.subplots(1, 3, figsize=(6.4, 2.6), sharey=True)
    for ax, rng in zip(axes, [16, 64, 256]):
        for impl in ['st', 'mt', 'wgpu']:
            for mach, ls, marker in [('laptop', '-', 'o'), ('jetson', (0, (3, 2)), 's')]:
                xs, ys = [], []
                for n in [1000, 10000, 100000, 1000000]:
                    v = synth.get((mach, 'room', n, rng, impl))
                    if v and v[0]['n']:
                        xs.append(n)
                        ys.append(v[0]['median'])
                if xs:
                    ax.plot(xs, ys, ls=ls, marker=marker, color=IMPL_COLOR[impl],
                            mfc='white' if mach == 'jetson' else IMPL_COLOR[impl],
                            label=f'{IMPLS[impl]}, {"laptop" if mach == "laptop" else "Jetson"}')
        ax.set_xscale('log')
        ax.set_yscale('log')
        ax.set_title(f'zasięg {rng} wokseli')
        ax.set_xlabel('punkty w klatce')
        budget_line(ax, 100, '100 ms')
    axes[0].set_ylabel('czas klatki [ms] (mediana)')
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=3, bbox_to_anchor=(0.5, -0.12))
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    save(fig, 'v1_syntetyczne')

    # Figure: recordings, r3v (0.1 m) and rover (0.02 m) configurations
    fig, axes = plt.subplots(1, 2, figsize=(6.4, 2.8), sharey=False)
    for ax, cfg, title in [(axes[0], 'r3v', 'konfiguracja domyślna (0,1 m)'),
                           (axes[1], 'rover', 'konfiguracja łazika (0,02 m)')]:
        y = 0
        ticks = []
        for s, sname in SETS.items():
            for mach in ['laptop', 'jetson']:
                bars = [(impl, real[(mach, s, cfg, impl)][0]) for impl in ['st', 'mt', 'wgpu']
                        if (mach, s, cfg, impl) in real and real[(mach, s, cfg, impl)][0]['n']]
                if not bars:
                    continue
                y0 = y
                for impl, st in bars:
                    ax.barh(y, st['median'], height=0.8, color=IMPL_COLOR[impl],
                            hatch='////' if mach == 'jetson' else None, edgecolor='white',
                            linewidth=0.5)
                    ax.plot([st['p95']], [y], marker='|', color=INK2, ms=6)
                    y += 1
                ticks.append((y0 + (len(bars) - 1) / 2,
                              f'{sname}, {"laptop" if mach == "laptop" else "Jetson"}'))
                y += 0.5
            y += 0.7
        ax.set_yticks([t for t, _ in ticks])
        ax.set_yticklabels([l for _, l in ticks])
        ax.invert_yaxis()
        ax.set_xlabel('czas klatki [ms], słupek: mediana, kreska: p95')
        ax.set_title(title)
        ax.grid(axis='y', visible=False)
    from matplotlib.patches import Patch
    handles = [Patch(color=IMPL_COLOR[i], label=IMPLS[i]) for i in IMPLS]
    handles.append(Patch(facecolor='white', edgecolor=INK2, hatch='////', label='Jetson'))
    fig.legend(handles=handles, loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.1))
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    save(fig, 'v1_nagrania')
    return synth, real


def v2(plt):
    rows = []
    curves = {}
    for mach, dirs in machine_dirs():
        r = merged(dirs, 'V2')
        base = {}
        for name, ss in r.items():
            m = re.match(r'^(.+?)-(st|mt(\d+))$', name)
            if not m:
                continue
            st = stats(pooled(ok(ss)))
            key = m.group(1)
            threads = 0 if m.group(2) == 'st' else int(m.group(3))
            curves.setdefault((mach, key), {})[threads] = st['median']
        for (mm, key), c in curves.items():
            if mm != mach:
                continue
            ref = c.get(1)
            for t, v in sorted(c.items()):
                rows.append([mach, key, t, v, ref / v if ref and v else np.nan,
                             c.get(0, np.nan) / v if v else np.nan])
    write_table('v2', ['machine', 'workload', 'threads(0=st)', 'median_ms', 'speedup_vs_mt1',
                       'speedup_vs_st'], rows)

    fig, axes = plt.subplots(1, 2, figsize=(6.4, 2.7), sharey=True)
    for ax, mach in zip(axes, ['laptop', 'jetson']):
        keys = [('room-p1000000-r64', 'room, 1M punktów'), ('cone-p1000000-r64', 'cone, 1M punktów'),
                ('room-p10000-r64', 'room, 10k punktów'), ('gazebo-erc2026', 'Gazebo'),
                ('oxford-keble-03', 'Oxford'), ('rover-20261121-235331', 'Łazik')]
        for i, (key, label) in enumerate(keys):
            c = curves.get((mach, key))
            if not c or 1 not in c:
                continue
            ts = sorted(t for t in c if t > 0)
            ax.plot(ts, [c[1] / c[t] for t in ts], marker='o', color=COLORS[i], label=label)
        cpus = 16 if mach == 'laptop' else 12
        ax.plot([1, cpus], [1, cpus], color=INK2, lw=0.8, ls=':', label='idealne')
        ax.set_title('laptop (16 wątków, 4P+8E rdzeni)' if mach == 'laptop'
                     else 'Jetson AGX Orin (12 rdzeni)')
        ax.set_xlabel('wątki')
        ax.set_xticks([1, 2, 4, 6, 8, 12, 16] if mach == 'laptop' else [1, 2, 4, 6, 8, 12])
    axes[0].set_ylabel('przyspieszenie względem 1 wątku')
    axes[0].set_ylim(0, 10)
    handles, labels = axes[1].get_legend_handles_labels()
    if len(labels) < len(axes[0].get_legend_handles_labels()[1]):
        handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.14))
    fig.tight_layout(rect=(0, 0.1, 1, 1))
    save(fig, 'v2_watki')
    return curves


def v3():
    rows = []
    for mach, dirs in machine_dirs():
        r = merged(dirs, 'V3')
        for name, ss in sorted(r.items()):
            m = re.match(r'^(.+)-(st|mt|wgpu)-compress(on|off)$', name)
            if not m:
                continue
            good = ok(ss)
            st = stats(pooled(good))
            out = stats(pooled(good, 'out_bytes'))
            changed = stats(pooled(good, 'changed'))
            rows.append([mach, m.group(1), m.group(2), m.group(3), st['median'], st['p95'],
                         out['median'], out['mean'], changed['median']])
    write_table('v3', ['machine', 'workload', 'impl', 'compress', 'median_ms', 'p95_ms',
                       'out_bytes_median', 'out_bytes_mean', 'changed_median'], rows)
    return rows


def v4_run(name):
    """(set, resolution, hashmap entries) of a V4 run name. Runs from before
    the hashmap was sized in entries end in -b<buckets>, 2 entries each."""
    m = re.match(r'^(.+)-res([\d.]+)-([be])(\d+)$', name)
    size = int(m.group(4))
    return m.group(1), float(m.group(2)), 2 * size if m.group(3) == 'b' else size


def v4(plt):
    """Lost voxels of the GPU hashmap: checkpoints every 50 frames, compared with mt."""
    rows = []
    curves = {}
    for d in [LAPTOP, laptop_rover()]:
        if not d:
            continue
        for path in sorted(__import__('glob').glob(os.path.join(d, 'V4', '*-checkpoints.csv'))):
            name = os.path.basename(path)[:-len('-checkpoints.csv')]
            key = v4_run(name)
            c = read_csv(path)
            if not c or not len(c.get('frame', [])):
                continue
            summ = runs(d, 'V4').get(name, [{}])[0]
            last = -1
            missing = c['missing'][last]
            ref = c['ref_built'][last]
            rows.append([*key, int(c['frame'][last]),
                         int(ref), int(missing), int(c['extra'][last]),
                         missing / ref if ref else np.nan, float(np.max(c['load'])),
                         float(np.max(c['missing'] / np.maximum(c['ref_built'], 1))),
                         summ.get('gpu_bytes', np.nan), summ.get('status', '')])
            curves[key] = c
        for name, ss in runs(d, 'V4').items():
            if not os.path.exists(os.path.join(d, 'V4', f'{name}-checkpoints.csv')):
                rows.append([*v4_run(name), 0, 0, 0, 0,
                             np.nan, np.nan, np.nan, ss[0].get('gpu_bytes', np.nan),
                             ss[0].get('status', '') + ' ' + str(ss[0].get('error', ''))[:80]])
    write_table('v4', ['set', 'res', 'entries', 'last_frame', 'ref_built', 'missing', 'extra',
                       'missing_frac_end', 'max_load', 'max_missing_frac', 'gpu_bytes',
                       'status'], rows)

    if not curves:
        return rows
    sets = sorted({k[0] for k in curves if not k[0].startswith('rover')})
    fig, axes = plt.subplots(1, len(sets), figsize=(6.4, 2.6), sharey=True, squeeze=False)
    for ax, s in zip(axes[0], sets):
        keys = sorted(k for k in curves if k[0] == s and k[1] == 0.02)
        for i, k in enumerate(keys):
            c = curves[k]
            frac = c['missing'] / np.maximum(c['ref_built'], 1) * 100
            ax.plot(c['frame'], frac, color=COLORS[i], label=f'{k[2] // 1024}k wpisów')
        ax.set_title(f'{SETS.get(s, s)}, 0,02 m')
        ax.set_xlabel('klatka')
    axes[0][0].set_ylabel('zgubione woksele [%]')
    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=5, bbox_to_anchor=(0.5, -0.1))
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    save(fig, 'v4_wpisy')
    return rows


def v5(plt):
    rows = []
    data = {}
    for mach, dirs in machine_dirs():
        r = merged(dirs, 'V5')
        for name, ss in r.items():
            m = re.match(r'^(.+)-res([\d.]+)-(mt|wgpu)$', name)
            if not m:
                continue
            good = ok(ss)
            st = stats(pooled(good))
            built = np.nanmedian([s.get('built_end', np.nan) for s in good]) if good else np.nan
            rss = np.nanmedian([s.get('rss_hwm_kb', np.nan) for s in good]) if good else np.nan
            gpu = np.nanmedian([s.get('gpu_bytes', np.nan) for s in good]) if good else np.nan
            rows.append([mach, m.group(1), float(m.group(2)), m.group(3), len(good), st['median'],
                         st['p95'], built, rss / 1024, gpu / 2**20])
            data[(mach, m.group(1), float(m.group(2)), m.group(3))] = st
    rows.sort()
    write_table('v5', ['machine', 'set', 'res', 'impl', 'reps', 'median_ms', 'p95_ms',
                       'built_end', 'rss_hwm_mib', 'gpu_mib'], rows)

    fig, axes = plt.subplots(1, 3, figsize=(6.4, 2.5), sharey=True)
    for ax, s in zip(axes, SETS):
        for impl in ['mt', 'wgpu']:
            for mach, ls, marker in [('laptop', '-', 'o'), ('jetson', (0, (3, 2)), 's')]:
                xs = [r for r in [0.02, 0.05, 0.1, 0.2] if (mach, s, r, impl) in data]
                if not xs:
                    continue
                ax.plot(xs, [data[(mach, s, r, impl)]['median'] for r in xs], ls=ls,
                        marker=marker, color=IMPL_COLOR[impl],
                        mfc='white' if mach == 'jetson' else IMPL_COLOR[impl],
                        label=f'{IMPLS[impl]}, {"laptop" if mach == "laptop" else "Jetson"}')
        ax.set_xscale('log')
        ax.set_yscale('log')
        ax.set_xticks([0.02, 0.05, 0.1, 0.2])
        ax.set_xticklabels(['0,02', '0,05', '0,1', '0,2'])
        ax.minorticks_off()
        ax.set_title(SETS[s])
        ax.set_xlabel('rozdzielczość [m]')
        budget_line(ax, 100, '100 ms')
    axes[0].set_ylabel('czas klatki [ms] (mediana)')
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.1))
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    save(fig, 'v5_rozdzielczosc')
    return rows


def v6():
    """vanish: frames until the removed obstacle is gone (obstacle present for 50 frames)."""
    rows = []
    r = runs(LAPTOP, 'V6')
    for name, ss in sorted(r.items()):
        if not name.startswith('vanish-'):
            continue
        c = read_csv(ss[0]['_csv'])
        if not c:
            continue
        frames = c['frame']
        obst = c['obstacle_built']
        before = obst[frames == 49][0] if np.any(frames == 49) else np.nan
        after = np.where((frames >= 50) & (obst <= 0))[0]
        half = np.where((frames >= 50) & (obst <= before / 2))[0]
        gone = frames[after[0]] - 49 if len(after) else np.nan
        halfway = frames[half[0]] - 49 if len(half) else np.nan
        rows.append([name[len('vanish-'):], int(before), halfway, gone,
                     float(np.median(c['time_ms']))])
    write_table('v6_vanish', ['config', 'obstacle_voxels', 'frames_to_half', 'frames_to_zero',
                              'median_ms'], rows)
    return rows


def v7():
    rows = []
    for name, ss in sorted(runs(LAPTOP, 'V7').items()):
        if name.endswith('-full'):
            s = ss[0]
            rows.append([name, 'full', s.get('frames'), np.nan, np.nan, s.get('rss_hwm_kb', 0) / 1024,
                         s.get('tree_bytes', 0) / 2**20, s.get('built_end')])
            continue
        good = ok(ss)
        st = stats(pooled(good))
        rows.append([name, len(good), good[0].get('frames') if good else 0, st['median'],
                     st['p95'], np.median([s.get('rss_hwm_kb', 0) for s in good]) / 1024,
                     np.median([s.get('tree_bytes', 0) for s in good]) / 2**20,
                     np.median([s.get('built_end', 0) for s in good])])
    write_table('v7', ['run', 'reps', 'frames', 'median_ms', 'p95_ms', 'rss_hwm_mib', 'tree_mib',
                       'built_end'], rows)
    # The same 50 frames with the r3v voxelizer (V1 per frame CSVs, first 50 frames)
    cmp_rows = []
    for s in ['gazebo-erc2026', 'oxford-keble-03']:
        for impl in ['st', 'mt', 'wgpu']:
            ss = ok(runs(LAPTOP, 'V1').get(f'{s}-r3v-{impl}', []))
            t = np.concatenate([read_csv(x['_csv'])['time_ms'][:50] for x in ss]) if ss else []
            st = stats(t)
            cmp_rows.append([s, impl, st['median'], st['p95']])
    write_table('v7_r3v_first50', ['set', 'impl', 'median_ms', 'p95_ms'], cmp_rows)
    return rows


def main():
    plt = plt_setup()
    which = sys.argv[1:] or ['v1', 'v2', 'v3', 'v4', 'v5', 'v6', 'v7']
    if 'v1' in which:
        v1(plt)
    if 'v2' in which:
        v2(plt)
    if 'v3' in which:
        v3()
    if 'v4' in which:
        v4(plt)
    if 'v5' in which:
        v5(plt)
    if 'v6' in which:
        v6()
    if 'v7' in which:
        v7()


if __name__ == '__main__':
    main()
