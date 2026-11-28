#!/usr/bin/env python3
"""S1-S3: the ROS nodes on the recordings. Tables in analysis/out, figures in
r3v-docs/assets/wyniki."""

import glob
import json
import os
import re
import sys

import numpy as np

from common import (COLORS, INK2, JETSON, LAPTOP, OUT as OUT_DIR, budget_line, laptop_rover,
                    plt_setup, read_csv, save, stats, write_table)

CLK_TCK = 100
MACH = {'laptop': 'laptop', 'jetson': 'Jetson'}
SETS = {'gazebo-erc2026': 'Gazebo', 'rover-20261121-235331': 'Łazik'}

TIME = re.compile(r"\[(\d+)\.(\d{9})\] \[r3v_")
ADD = re.compile(r"\[r3v_voxelizer\]: Point cloud '\w+' stamped (\d+) ns: (\d+) points, "
                 r"add_points ([\d.]+) ms, (\d+) blocks changed")
PUB = re.compile(r"\[r3v_voxelizer\]: Publishing (DELTA|FULL) message (\d+) of the "
                 r"(voxel map|downsampled voxel map) stamped (\d+) ns: (\d+) bytes, (\d+) encoded "
                 r"in ([\d.]+) ms")
FRAME = re.compile(r"\[r3v_renderer\]: Frame: voxels ([\d.]+) ms, robot ([\d.]+) ms, render and "
                   r"publish ([\d.]+) ms")
IMG = re.compile(r"\[(\d+\.\d+)\] \[r3v_renderer\]: Published the voxel map image stamped (\d+) "
                 r"ns, voxels stamped (\d+) ns")
RUN = re.compile(r'^(.+)-(\d+)x(\d+)-(greedy|mc)-rep(\d+)$')


def machine_dirs():
    return [('laptop', [LAPTOP, laptop_rover()]), ('jetson', [JETSON])]


def parse_log(path):
    add, pub, frame, img = [], [], [], []
    with open(path, errors='replace') as f:
        for line in f:
            if 'r3v_voxelizer' in line:
                m = ADD.search(line)
                if m:
                    t = TIME.search(line)
                    logged = int(t.group(1)) * 10**9 + int(t.group(2)) if t else 0
                    add.append((int(m.group(1)), int(m.group(2)), float(m.group(3)),
                                int(m.group(4)), logged))
                    continue
                m = PUB.search(line)
                if m:
                    pub.append((m.group(1), m.group(3), int(m.group(4)), int(m.group(5)),
                                int(m.group(6)), float(m.group(7))))
            elif 'r3v_renderer' in line:
                m = FRAME.search(line)
                if m:
                    frame.append((float(m.group(1)), float(m.group(2)), float(m.group(3))))
                    continue
                m = IMG.search(line)
                if m:
                    t = TIME.search(line)
                    logged = int(t.group(1)) * 10**9 + int(t.group(2)) if t else 0
                    img.append((int(m.group(2)), int(m.group(3)), logged))
    return add, pub, frame, img


def cpu_rss(path):
    """CPU use (% of one core) and peak RSS (MiB) of the node process."""
    c = read_csv(path)
    if not c or not len(c.get('t_ns', [])):
        return np.nan, np.nan
    t = c['t_ns'] / 1e9
    ticks = c['utime'] + c['stime']
    # Only while the recording plays: where the process uses the CPU at all
    dt = np.diff(t)
    dticks = np.diff(ticks)
    busy = dticks > 0
    if not np.any(busy):
        return 0.0, float(np.max(c['rss_kb'])) / 1024
    first, last = np.argmax(busy), len(busy) - 1 - np.argmax(busy[::-1])
    cpu = (ticks[last + 1] - ticks[first]) / CLK_TCK / (t[last + 1] - t[first]) * 100
    return float(cpu), float(np.max(c['rss_kb'])) / 1024


def latencies(run_dir, img, cloud_topic_prefix='/'):
    """Delay from a cloud's arrival to the arrival of the first image that
    shows it (probe times, one clock)."""
    path = os.path.join(run_dir, 'messages.csv')
    if not os.path.exists(path):
        return np.array([])
    # ns stamps as exact ints (a float64 loses them)
    cloud_recv, img_recv = {}, {}
    with open(path) as f:
        next(f, None)
        for line in f:
            parts = line.split(',')
            if len(parts) < 3 or not parts[2]:
                continue
            topic, recv_ns, stamp_ns = parts[0], int(parts[1]), int(parts[2])
            if topic == '/r3v/image':
                img_recv[stamp_ns] = recv_ns
            elif topic not in ('/r3v/voxels', '/r3v/voxels_downsampled'):
                cloud_recv.setdefault(stamp_ns, recv_ns)
    first = {}
    for istamp, vstamp, _ in img:
        r = img_recv.get(istamp)
        if r is None:
            continue
        if vstamp not in first or r < first[vstamp]:
            first[vstamp] = r
    out = [(first[v] - cloud_recv[v]) / 1e6 for v in first if v in cloud_recv]
    return np.array(out)


def node_latencies(add, img):
    """From the start of add_points of a cloud to the publication of the
    first image showing it, both from the node log (one clock, no probe)."""
    start = {a[0]: a[4] - a[2] * 1e6 for a in add}
    first = {}
    for _, vstamp, logged in img:
        if vstamp in start and (vstamp not in first or logged < first[vstamp]):
            first[vstamp] = logged
    return np.array([(first[v] - start[v]) / 1e6 for v in first])


def publish_rate(img):
    """Images per second the renderer published (node log)."""
    t = sorted(logged for _, _, logged in img)
    if len(t) < 2:
        return np.nan
    t = np.array(t) / 1e9
    # while the recording plays: drop the idle head and tail (gaps over 1 s)
    return (len(t) - 1) / (t[-1] - t[0])


def image_rate(run_dir):
    """Images per second the probe got while the recording played (clouds
    arriving), so the start and the end do not count."""
    path = os.path.join(run_dir, 'messages.csv')
    clouds, images = [], []
    with open(path) as f:
        next(f, None)
        for line in f:
            parts = line.split(',')
            if parts[0] == '/r3v/image':
                images.append(int(parts[1]))
            elif parts[0] not in ('/r3v/voxels', '/r3v/voxels_downsampled'):
                clouds.append(int(parts[1]))
    if len(clouds) < 2:
        return np.nan
    t0, t1 = min(clouds), max(clouds)
    n = sum(1 for t in images if t0 <= t <= t1)
    return n / ((t1 - t0) / 1e9)


def s1(plt):
    rows = []
    per = {}
    for mach, dirs in machine_dirs():
        for d in dirs:
            if not d:
                continue
            for run_dir in sorted(glob.glob(os.path.join(d, 'S1', '*-rep*'))):
                m = RUN.match(os.path.basename(run_dir))
                if not m or not os.path.exists(os.path.join(run_dir, 'nodes.log')):
                    continue
                add, pub, frame, img = parse_log(os.path.join(run_dir, 'nodes.log'))
                cpu, rss = cpu_rss(os.path.join(run_dir, 'processes.csv'))
                lat = latencies(run_dir, img)
                nlat = node_latencies(add, img)
                key = (mach, m.group(1), int(m.group(2)), int(m.group(3)), m.group(4))
                e = per.setdefault(key, {'add': [], 'frame': [], 'render': [], 'lat': [],
                                         'cpu': [], 'rss': [], 'clouds': 0, 'images': 0,
                                         'bytes': [], 'reps': 0, 'retried': 0})
                e['reps'] += 1
                e['add'] += [a[2] for a in add[1:]]  # the first cloud allocates
                e['frame'] += [sum(f) for f in frame if f[2] > 0]
                e['render'] += [f[2] for f in frame if f[2] > 0]
                e['lat'] += list(lat)
                e.setdefault('nlat', []).extend(nlat)
                e.setdefault('pub', []).append(publish_rate(img))
                e['cpu'].append(cpu)
                e['rss'].append(rss)
                e['clouds'] += len(add)
                e['images'] += len({i for i, _, _ in img})
                e.setdefault('fps', []).append(image_rate(run_dir))
                e['bytes'] += [p[3] for p in pub if p[0] == 'DELTA' and p[1] == 'voxel map']
                cfg = open(os.path.join(run_dir, 'config.yaml')).read()
                if 'multi_threaded' in cfg:
                    e['retried'] += 1
    for key, e in sorted(per.items()):
        a, fr, rd, la = stats(e['add']), stats(e['frame']), stats(e['render']), stats(e['lat'])
        rows.append([*key, e['reps'], e['retried'], e['clouds'], e['images'], a['median'],
                     a['p95'], fr['median'], fr['p95'], rd['median'], rd['p95'], la['median'],
                     la['p95'], la['max'], float(np.nanmedian(e['cpu'])),
                     float(np.nanmax(e['rss'])), stats(e['bytes'])['median'],
                     float(np.nanmedian(e['fps'])), float(np.nanmedian(e['pub'])),
                     stats(e['nlat'])['median'], stats(e['nlat'])['p95'],
                     stats(e['nlat'])['max']])
    write_table('s1', ['machine', 'set', 'width', 'height', 'mode', 'reps', 'mt_fallback',
                       'clouds', 'images', 'add_points_median_ms', 'add_points_p95_ms',
                       'frame_median_ms', 'frame_p95_ms', 'render_publish_median_ms',
                       'render_publish_p95_ms', 'latency_median_ms', 'latency_p95_ms',
                       'latency_max_ms', 'cpu_percent_one_core', 'rss_max_mib',
                       'delta_bytes_median', 'probe_image_fps', 'published_fps',
                       'node_latency_median_ms', 'node_latency_p95_ms', 'node_latency_max_ms'],
                rows)

    # Figure: latency distributions (S3), laptop vs Jetson, per recording
    keys = [k for k in per if k[4] == 'greedy' and len(per[k].get('nlat', []))]
    if keys:
        fig, axes = plt.subplots(1, 2, figsize=(6.4, 2.6), sharey=True)
        for ax, s in zip(axes, SETS):
            ax.set_ylim(0, 102)
            i = 0
            for mach, ls in [('laptop', '-'), ('jetson', (0, (3, 2)))]:
                for w, h in [(720, 480), (1280, 720)]:
                    e = per.get((mach, s, w, h, 'greedy'))
                    if not e or not len(e.get('nlat', [])):
                        continue
                    v = np.sort(e['nlat'])
                    ax.plot(v, np.arange(1, len(v) + 1) / len(v) * 100, ls=ls,
                            color=COLORS[0 if w == 720 else 1], lw=1.4,
                            label=f'{MACH[mach]}, {w}x{h}')
                    i += 1
            ax.axvline(200, color='#d03b3b', lw=0.9, ls=(0, (4, 3)))
            ax.annotate('200 ms', xy=(200, 2), xytext=(3, 0), textcoords='offset points',
                        fontsize=7.5, color='#d03b3b')
            ax.set_xlim(0, 700 if s.startswith('gazebo') else 300)
            ax.set_title(SETS[s])
            ax.set_xlabel('opóźnienie od chmury do obrazu [ms]')
        axes[0].set_ylabel('chmury [%] (dystrybuanta)')
        handles, labels = axes[0].get_legend_handles_labels()
        fig.legend(handles, labels, loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.1))
        fig.tight_layout(rect=(0, 0.07, 1, 1))
        save(fig, 's3_opoznienie')
    return per


def s2(plt):
    rows = []
    data = {}
    for d in [LAPTOP, laptop_rover()]:
        if not d:
            continue
        for run_dir in sorted(glob.glob(os.path.join(d, 'S2', '*-rate*'))):
            m = re.match(r'^(.+)-(none|zstd\d+)-rate(\d+)$', os.path.basename(run_dir))
            c = read_csv(os.path.join(run_dir, 'messages.csv'))
            if not m or not c:
                continue
            topics = c['topic']
            recv = c['recv_ns'] / 1e9
            clouds = np.array([t not in ('/r3v/voxels', '/r3v/voxels_downsampled') for t in topics])
            if not np.any(clouds):
                continue
            t0, t1 = recv[clouds].min(), recv[clouds].max()
            dur = t1 - t0
            out = []
            for topic in ['/r3v/voxels', '/r3v/voxels_downsampled']:
                sel = np.array([t == topic for t in topics]) & (recv >= t0) & (recv <= t1 + 0.2)
                b = c['bytes'][sel]
                out += [float(b.sum() * 8 / dur / 1000), float(np.median(b)) if len(b) else 0,
                        float(np.max(b)) if len(b) else 0, int(sel.sum())]
            key = (m.group(1), m.group(2), int(m.group(3)))
            data[key] = out
            rows.append([*key, dur, *out])
    write_table('s2_voxels', ['set', 'compression', 'rate', 'seconds', 'full_kbit_s',
                              'full_msg_median_b', 'full_msg_max_b', 'full_msgs',
                              'down_kbit_s', 'down_msg_median_b', 'down_msg_max_b',
                              'down_msgs'], rows)

    h264 = []
    for d in [LAPTOP, laptop_rover()]:
        if not d:
            continue
        for run_dir in sorted(glob.glob(os.path.join(d, 'S2', 'h264', '*'))):
            sizes_path = os.path.join(run_dir, 'sizes.json')
            if not os.path.exists(sizes_path):
                continue
            sizes = json.load(open(sizes_path))
            for label in ['crf18', 'crf23', 'crf28', 'cbr1600k']:
                psnr_path = os.path.join(run_dir, f'{label}-psnr.log')
                if not os.path.exists(psnr_path) or f'{label}.mp4' not in sizes:
                    continue
                mse = []
                with open(psnr_path) as f:
                    for line in f:
                        mm = re.search(r'mse_avg:([\d.]+)', line)
                        if mm:
                            mse.append(float(mm.group(1)))
                ssim = []
                with open(os.path.join(run_dir, f'{label}-ssim.log')) as f:
                    for line in f:
                        mm = re.search(r'All:([\d.]+)', line)
                        if mm:
                            ssim.append(float(mm.group(1)))
                frames = len(mse)
                seconds = frames / 15
                psnr = 10 * np.log10(255 ** 2 / np.mean(mse)) if mse else np.nan
                h264.append([os.path.basename(run_dir), label, frames,
                             sizes[f'{label}.mp4'] * 8 / seconds / 1000, psnr,
                             float(np.median(ssim)), float(np.min(ssim))])
    write_table('s2_h264', ['run', 'encoding', 'frames', 'kbit_s', 'psnr_db', 'ssim_median',
                            'ssim_min'], h264)

    if data:
        sets = sorted({k[0] for k in data})
        crf23 = {}
        aligned = os.path.join(OUT_DIR, 's2_h264_aligned.csv')
        if os.path.exists(aligned):
            for r in read_rows(aligned):
                if r['encoding'] == 'crf23' and '720x480' in r['video']:
                    crf23['gazebo-erc2026' if 'gazebo' in r['video'] else
                          'rover-20261121-235331'] = float(r['kbit_s']) / 1000
        fig, axes = plt.subplots(1, len(sets), figsize=(6.4, 2.6), sharey=True, squeeze=False)
        for ax, s in zip(axes[0], sets):
            for i, (comp, label) in enumerate([('none', 'pełny, bez kompresji'),
                                               ('zstd1', 'pełny, zstd 1'),
                                               ('zstd19', 'pełny, zstd 19')]):
                rates = [r for r in [5, 10, 15, 30] if (s, comp, r) in data]
                ax.plot(rates, [data[(s, comp, r)][0] / 1000 for r in rates], marker='o',
                        color=COLORS[i], label=label)
            rates = [r for r in [5, 10, 15, 30] if (s, 'zstd1', r) in data]
            ax.plot(rates, [data[(s, 'zstd1', r)][4] / 1000 for r in rates], marker='s',
                    color=COLORS[3], label='zmniejszony, zstd 1')
            ax.axhline(1.6, color=INK2, lw=0.9, ls=':')
            ax.annotate('H.264 1,6 Mbit/s', xy=(0, 1.6), xycoords=('axes fraction', 'data'),
                        xytext=(2, -9), textcoords='offset points', ha='left', fontsize=7.5,
                        color=INK2)
            if s in crf23:
                ax.axhline(crf23[s], color=INK2, lw=0.9, ls=(0, (4, 2)))
                ax.annotate(f'H.264 CRF 23, 720x480: {crf23[s]:.1f} Mbit/s'.replace('.', ','),
                            xy=(1, crf23[s]), xycoords=('axes fraction', 'data'), xytext=(-2, 2),
                            textcoords='offset points', ha='right', fontsize=7.5, color=INK2)
            ax.set_ylim(0, 10)
            ax.set_xticks([5, 10, 15, 30])
            ax.set_title({'gazebo-erc2026': 'Gazebo', 'rover-20261121-235331': 'Łazik'}.get(s, s))
            ax.set_xlabel('częstotliwość strumienia [Hz]')
        axes[0][0].set_ylabel('pasmo [Mbit/s]')
        handles, labels = axes[0][0].get_legend_handles_labels()
        fig.legend(handles, labels, loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.1))
        fig.tight_layout(rect=(0, 0.07, 1, 1))
        save(fig, 's2_pasmo')
    return rows, h264


def read_rows(path):
    import csv
    return list(csv.DictReader(open(path)))


def h264_rerun():
    """analysis/out/h264/<video>/ from h264.sh: frame aligned PSNR/SSIM."""
    rows = []
    for d in sorted(glob.glob(os.path.join(OUT_DIR, 'h264', '*'))):
        if not os.path.exists(os.path.join(d, 'sizes.txt')):
            continue
        sizes = {}
        for line in open(os.path.join(d, 'sizes.txt')):
            path, size = line.split()
            sizes[os.path.basename(path)] = int(size)
        frames = int(open(os.path.join(d, 'frames.txt')).read().strip() or 0)
        seconds = frames / 15
        name = os.path.basename(d)
        lossless = [v for k, v in sizes.items() if k.endswith('.mkv')]
        for label in ['crf18', 'crf23', 'crf28', 'cbr1600k']:
            if f'{label}.mp4' not in sizes:
                continue
            mse, psnr_frames, ssim = [], [], []
            for line in open(os.path.join(d, f'{label}-psnr.log')):
                m = re.search(r'mse_avg:([\d.]+)', line)
                if m:
                    mse.append(float(m.group(1)))
            for line in open(os.path.join(d, f'{label}-ssim.log')):
                m = re.search(r'All:([\d.]+)', line)
                if m:
                    ssim.append(float(m.group(1)))
            mse = np.array(mse)
            psnr = 10 * np.log10(255 ** 2 / np.maximum(mse, 1e-9))
            rows.append([name, label, frames, sizes[f'{label}.mp4'] * 8 / seconds / 1000,
                         lossless[0] * 8 / seconds / 1000 if lossless else np.nan,
                         10 * np.log10(255 ** 2 / np.mean(mse)), float(np.median(psnr)),
                         float(np.percentile(psnr, 5)), float(np.median(ssim)),
                         float(np.percentile(ssim, 5))])
    write_table('s2_h264_aligned', ['video', 'encoding', 'frames', 'kbit_s', 'lossless_kbit_s',
                                    'psnr_db', 'psnr_median_db', 'psnr_p5_db', 'ssim_median',
                                    'ssim_p5'], rows)
    return rows


def main():
    plt = plt_setup()
    which = sys.argv[1:] or ['s1', 's2', 'h264']
    if 's1' in which:
        s1(plt)
    if 's2' in which:
        s2(plt)
    if 'h264' in which:
        h264_rerun()


if __name__ == '__main__':
    main()
