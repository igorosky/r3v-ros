#!/usr/bin/env python3
"""Figure of the map quality (V5, V7, R6) from analysis/out/quality.csv."""

import csv
import os
import re

from common import COLORS, INK2, OUT, plt_setup, save

SETS = {'gazebo-erc2026-gt': 'Gazebo', 'oxford-keble-03': 'Oxford'}


def main():
    rows = list(csv.DictReader(open(os.path.join(OUT, 'quality.csv'))))
    plt = plt_setup()
    fig, axes = plt.subplots(1, 2, figsize=(6.4, 2.6), sharey=True)
    for ax, (prefix, title) in zip(axes, SETS.items()):
        pts = []
        for r in rows:
            m = re.match(rf'^{re.escape(prefix)}-res([\d.]+)-full$', r['name'])
            if r['group'] == 'V5' and m:
                pts.append((float(m.group(1)), float(r['f5']), float(r['f10'])))
        pts.sort()
        if pts:
            xs = [p[0] for p in pts]
            ax.plot(xs, [p[1] for p in pts], marker='o', color=COLORS[0], label='F1 przy 5 cm')
            ax.plot(xs, [p[2] for p in pts], marker='o', color=COLORS[1], label='F1 przy 10 cm')
        for r in rows:
            if r['group'] == 'V7' and r['name'].startswith(prefix):
                ax.plot([0.1], [float(r['f5'])], marker='D', ls='', color=COLORS[0], mfc='white',
                        label='OctoMap, 5 cm')
                ax.plot([0.1], [float(r['f10'])], marker='D', ls='', color=COLORS[1], mfc='white',
                        label='OctoMap, 10 cm')
        for r in rows:
            m = re.match(rf'^{re.escape(prefix)}-res([\d.]+)-(greedy|mc)$', r['name'])
            if r['group'] == 'R6' and m and m.group(2) == 'mc':
                ax.plot([float(m.group(1))], [float(r['f10'])], marker='^', ls='', color=COLORS[2],
                        label='siatka MC, 10 cm')
        ax.set_xscale('log')
        ax.set_xticks([0.02, 0.05, 0.1, 0.2])
        ax.set_xticklabels(['0,02', '0,05', '0,1', '0,2'])
        ax.minorticks_off()
        ax.set_ylim(0, 1)
        ax.set_title(title)
        ax.set_xlabel('rozdzielczość [m]')
    axes[0].set_ylabel('F1')
    handles, labels = [], []
    for ax in axes:
        for h, l in zip(*ax.get_legend_handles_labels()):
            if l not in labels:
                handles.append(h)
                labels.append(l)
    fig.legend(handles, labels, loc='lower center', ncol=5, bbox_to_anchor=(0.5, -0.1))
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    save(fig, 'v5_jakosc')


if __name__ == '__main__':
    main()
