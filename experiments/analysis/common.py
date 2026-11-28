"""Shared helpers of the analysis scripts: where the results are, reading the
summaries and per frame CSVs of voxbench/renderbench/octobench, statistics and
the plot style. Plain numpy + matplotlib (what the host has)."""

import csv
import glob
import json
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EXP = os.path.dirname(HERE)
RESULTS = os.path.join(EXP, 'results')
DATA = os.path.join(EXP, 'data')
OUT = os.path.join(HERE, 'out')
FIGS = os.environ.get('R3V_FIGS', os.path.join(EXP, '..', '..', 'r3v-docs', 'assets', 'wyniki'))

LAPTOP = os.path.join(RESULTS, 'igor-Zenbook-20261118-154404')
JETSON = os.path.join(RESULTS, 'jetson-agx-orin-20261122-001540')


def laptop_rover():
    """Laptop runs on the rover recording (2026-11-24, --no-synthetic)."""
    found = sorted(d for d in glob.glob(os.path.join(RESULTS, 'igor-Zenbook-202611[2-3]*'))
                   if not d.endswith('-quick'))
    return found[-1] if found else None


MACHINES = {'laptop': 'Laptop (i5-1240P, Iris Xe)', 'jetson': 'Jetson AGX Orin'}

os.makedirs(OUT, exist_ok=True)
os.makedirs(FIGS, exist_ok=True)

REP = re.compile(r'^(?P<name>.+)-rep(?P<rep>\d+)\.json$')


def runs(result_dir, stage):
    """name -> list of summaries (dicts) of all repetitions, each with
    'rep' and '_csv' (path of the per frame CSV, may be missing)."""
    found = {}
    if not result_dir:
        return found
    for path in sorted(glob.glob(os.path.join(result_dir, stage, '*-rep*.json'))):
        m = REP.match(os.path.basename(path))
        if not m:
            continue
        with open(path) as f:
            try:
                summary = json.load(f)
            except json.JSONDecodeError:
                continue
        summary['rep'] = int(m.group('rep'))
        summary['_csv'] = path[:-len('.json')] + '.csv'
        found.setdefault(m.group('name'), []).append(summary)
    return found


def read_csv(path):
    """Columns of a CSV as numpy arrays (float where possible)."""
    if not path or not os.path.exists(path):
        return {}
    with open(path, newline='') as f:
        rows = list(csv.reader(f))
    if len(rows) < 1:
        return {}
    header, body = rows[0], rows[1:]
    cols = {}
    for i, key in enumerate(header):
        values = [r[i] if i < len(r) else '' for r in body]
        try:
            cols[key] = np.array([float(v) if v not in ('', 'nan') else np.nan for v in values])
        except ValueError:
            cols[key] = np.array(values, dtype=object)
    return cols


def frame_times(summary, column='time_ms', skip_warmup=True):
    """Per frame times of one run (warmup frames dropped)."""
    cols = read_csv(summary.get('_csv'))
    if column not in cols:
        return np.array([])
    t = cols[column]
    if skip_warmup and 'warmup' in cols:
        warm = cols['warmup']
        keep = np.array([str(w).lower() != 'true' for w in warm])
        t = t[keep]
    return t[~np.isnan(t)]


def pooled(summaries, column='time_ms', skip_warmup=True):
    """Per frame values of all repetitions together."""
    parts = [frame_times(s, column, skip_warmup) for s in summaries]
    parts = [p for p in parts if len(p)]
    return np.concatenate(parts) if parts else np.array([])


def stats(values):
    v = np.asarray(values, dtype=float)
    v = v[~np.isnan(v)]
    if not len(v):
        return {'n': 0, 'median': np.nan, 'p95': np.nan, 'mean': np.nan, 'max': np.nan}
    return {'n': len(v), 'median': float(np.median(v)), 'p95': float(np.percentile(v, 95)),
            'mean': float(np.mean(v)), 'max': float(np.max(v))}


def ok(summaries):
    return [s for s in summaries if s.get('status', 'ok') == 'ok']


def write_table(name, header, rows):
    """analysis/out/<name>.csv: the numbers the text quotes."""
    path = os.path.join(OUT, name + '.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        for r in rows:
            w.writerow([f'{x:.4g}' if isinstance(x, float) else x for x in r])
    return path


# ---------------------------------------------------------------------------
# Plot style (static figures for the PDF: light, thin marks, recessive grid)

COLORS = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4', '#008300', '#6250d6', '#e34948']
INK = '#0b0b0b'
INK2 = '#52514e'
GRID = '#e2e1dc'
CRIT = '#d03b3b'


def plt_setup():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    names = {f.name for f in font_manager.fontManager.ttflist}
    family = 'Latin Modern Sans' if 'Latin Modern Sans' in names else 'DejaVu Sans'
    plt.rcParams.update({
        'font.family': family,
        'font.size': 9,
        'axes.titlesize': 9.5,
        'axes.labelsize': 9,
        'legend.fontsize': 8,
        'xtick.labelsize': 8,
        'ytick.labelsize': 8,
        'axes.edgecolor': INK2,
        'axes.labelcolor': INK,
        'axes.linewidth': 0.6,
        'xtick.color': INK2,
        'ytick.color': INK2,
        'xtick.major.width': 0.6,
        'ytick.major.width': 0.6,
        'axes.grid': True,
        'grid.color': GRID,
        'grid.linewidth': 0.6,
        'axes.axisbelow': True,
        'axes.spines.top': False,
        'axes.spines.right': False,
        'lines.linewidth': 1.6,
        'lines.markersize': 4.5,
        'legend.frameon': False,
        'svg.fonttype': 'path',
        'svg.hashsalt': 'r3v',
        'figure.dpi': 150,
    })
    return plt


def save(fig, name):
    path = os.path.join(FIGS, name + '.svg')
    fig.savefig(path, bbox_inches='tight', pad_inches=0.03, metadata={'Date': None})
    preview = os.environ.get('R3V_PREVIEW')
    if preview:
        os.makedirs(preview, exist_ok=True)
        fig.savefig(os.path.join(preview, name + '.png'), bbox_inches='tight', dpi=110)
    import matplotlib.pyplot as plt
    plt.close(fig)
    return path


def budget_line(ax, y, label, horizontal=True, where='left'):
    """A real time budget as a dashed reference line with its label."""
    if horizontal:
        ax.axhline(y, color=CRIT, lw=0.9, ls=(0, (4, 3)), zorder=1)
        right = where == 'right'
        ax.annotate(label, xy=(1 if right else 0, y), xycoords=('axes fraction', 'data'),
                    xytext=(-2 if right else 2, 2), textcoords='offset points',
                    ha='right' if right else 'left', va='bottom', fontsize=7.5, color=CRIT)
    else:
        ax.axvline(y, color=CRIT, lw=0.9, ls=(0, (4, 3)), zorder=1)
