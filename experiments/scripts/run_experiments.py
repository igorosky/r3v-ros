#!/usr/bin/env python3
"""Runs the measurements of r3v-docs/plan_eksperymentow.typ. Started by
in_container.sh inside the r3v-experiments image; see experiments/README.md.

Only raw data is collected: per frame timings, summaries, map dumps and logs,
analysed later. Every configuration of a performance measurement runs --reps
times as its own process, repetitions outermost so that a drift of the
machine (heat) spreads over all configurations. Quality measurements are
deterministic and run once.

Results go to /results/<stage>/, the state of every step to
/results/logs/status.csv and everything printed to /results/logs/.
"""

import argparse
import glob
import json
import os
import shutil
import signal
import subprocess
import sys
import time

import yaml

SRC = '/cache/src'
EXP = os.path.join(SRC, 'experiments')
SCRIPTS = os.path.join(EXP, 'scripts')
DATA = '/data'
OUT = '/results'
CACHE = '/cache'
ROBOTS = '/robots'
FRAMES = os.path.join(DATA, 'frames')
STAGES = ['prepare', 'V1', 'V2', 'V3', 'V4', 'V5', 'V6', 'V7',
          'R1', 'R2', 'R3', 'R4', 'R5', 'R6', 'S1', 'S2', 'S3']

# Defaults of r3v_ros/config/r3v.yaml and of the rover (core docker_files/r3v/r3v.yaml)
DEFAULT_BUCKETS = 1 << 17
ROVER = {'resolution': 0.02, 'buckets': 1 << 20, 'min_range': 0.3}
# GPU hashmap per resolution: the default at 0.1 m, the rover's at 0.02 m
BUCKETS = {0.02: 1 << 20, 0.05: 1 << 19, 0.1: 1 << 17, 0.2: 1 << 15}

OXFORD_URL = ('https://huggingface.co/datasets/ori-drs/oxford_spires_dataset/resolve/main/'
              'sequences/2024-03-12-keble-college-03/')
OXFORD_REFERENCE_URL = ('https://huggingface.co/datasets/ori-drs/oxford_spires_dataset/resolve/'
                        'main/ground_truth_map/keble-college/merged-cloud-1cm.pcd')
DEFAULT_CLOUD_TOPIC = '/fast_lio/cloud_registered_body_filtered'


class Context:
    def __init__(self, args):
        self.args = args
        self.quick = args.quick
        self.reps = args.reps if args.reps else (1 if args.quick else 5)
        self.max_frames = args.max_frames if args.max_frames is not None else (
            30 if args.quick else 300)
        self.cpus = os.cpu_count()
        os.makedirs(os.path.join(OUT, 'logs'), exist_ok=True)
        self.status = open(os.path.join(OUT, 'logs', 'status.csv'), 'a')
        if self.status.tell() == 0:
            self.status.write('time,stage,step,status,seconds,message\n')
        self.stage = 'start'

    def log(self, message):
        line = f'[{time.strftime("%H:%M:%S")}] {self.stage}: {message}'
        print(line, flush=True)
        with open(os.path.join(OUT, 'logs', 'run.log'), 'a') as f:
            f.write(line + '\n')

    def record(self, step, status, seconds=0.0, message=''):
        message = message.replace(',', ';').replace('\n', ' ')[:300]
        self.status.write(f'{time.strftime("%Y-%m-%dT%H:%M:%S")},{self.stage},{step},'
                          f'{status},{seconds:.1f},{message}\n')
        self.status.flush()

    def supersede(self, stage):
        """--resume: moves the results and the log of an earlier run of `stage`
        to superseded/<stage>-<date>/, so the stage starts clean."""
        old = [p for p in (os.path.join(OUT, stage), os.path.join(OUT, 'logs', f'{stage}.log'))
               if os.path.exists(p)]
        if not old:
            return
        target = os.path.join(OUT, 'superseded', f'{stage}-{time.strftime("%Y%m%d-%H%M%S")}')
        os.makedirs(target)
        for path in old:
            shutil.move(path, target)
        self.record('resume', 'superseded', message=f'earlier run in {os.path.relpath(target, OUT)}')

    def dir(self, *parts):
        path = os.path.join(OUT, self.stage, *parts)
        os.makedirs(path, exist_ok=True)
        return path

    def run(self, step, cmd, env=None, timeout=None, record_ok=False):
        """Runs `cmd`, its output appended to logs/<stage>.log. True when it
        succeeded; failures are recorded and the run goes on."""
        log_path = os.path.join(OUT, 'logs', f'{self.stage}.log')
        start = time.time()
        with open(log_path, 'a') as log:
            log.write(f'\n$ {" ".join(map(str, cmd))}\n')
            log.flush()
            try:
                result = subprocess.run(
                    [str(c) for c in cmd], stdout=log, stderr=subprocess.STDOUT,
                    env={**os.environ, **(env or {})}, timeout=timeout)
                code = result.returncode
            except subprocess.TimeoutExpired:
                code = 'timeout'
        seconds = time.time() - start
        if code != 0:
            self.record(step, 'failed', seconds, f'exit {code}, see logs/{self.stage}.log')
            self.log(f'{step}: failed ({code})')
            return False
        if record_ok:
            self.record(step, 'ok', seconds)
        return True


def compress_file(path):
    """zstd in place (map dumps and meshes), keeps the result only."""
    if os.path.exists(path):
        subprocess.run(['zstd', '-q', '-f', '--rm', '-T0', '-10', path], check=False)


# ---------------------------------------------------------------------------
# Data

def frame_sets():
    """Frame files: name -> description (from the .json next to them)."""
    sets = {}
    for path in sorted(glob.glob(os.path.join(FRAMES, '*.r3vf'))):
        name = os.path.basename(path)[:-len('.r3vf')]
        info = {}
        if os.path.exists(path[:-len('.r3vf')] + '.json'):
            with open(path[:-len('.r3vf')] + '.json') as f:
                info = json.load(f)
        sets[name] = {'path': path, **info}
    return sets


def perf_sets(ctx):
    """Frame files of performance measurements: one per source (the pipeline
    variant of a recording with ground truth stands for it)."""
    sets = frame_sets()
    return {n: s for n, s in sets.items() if not n.endswith('-gt')}


def quality_sets(ctx):
    """Frame files with a reference map: Oxford Spires and the ground truth
    variants of Gazebo recordings."""
    sets = frame_sets()
    return {n: s for n, s in sets.items() if n.startswith('oxford') or n.endswith('-gt')}


def bags(system=False):
    """Recordings: name -> (path, settings). `system`: only the ones for the
    system runs (not e.g. a ZED cloud alone)."""
    found = {}
    for meta in sorted(glob.glob(os.path.join(DATA, 'bags', '*', 'metadata.yaml'))):
        path = os.path.dirname(meta)
        settings = {'cloud_topic': DEFAULT_CLOUD_TOPIC, 'fixed_frame': 'map'}
        side = os.path.join(path, 'r3v-experiment.json')
        if os.path.exists(side):
            with open(side) as f:
                settings.update(json.load(f))
        with open(meta) as f:
            info = yaml.safe_load(f)['rosbag2_bagfile_information']
        settings['topics'] = [t['topic_metadata']['name']
                              for t in info.get('topics_with_message_count', [])]
        settings['duration_s'] = info.get('duration', {}).get('nanoseconds', 0) / 1e9
        if system and not settings.get('system_runs', True):
            continue
        found[os.path.basename(path)] = (path, settings)
    return found


def prepare(ctx):
    os.makedirs(FRAMES, exist_ok=True)
    # Oxford Spires
    target = os.path.join(FRAMES, 'oxford-keble-03.r3vf')
    if not os.path.exists(target) and not ctx.args.no_download:
        down = os.path.join(DATA, 'downloads', 'oxford-keble-03')
        os.makedirs(down, exist_ok=True)
        for name, url in [('gt-tum.txt', 'processed/trajectory/gt-tum.txt'),
                          ('undist-clouds.zip', 'processed/vilens-slam/undist-clouds.zip')]:
            if not os.path.exists(os.path.join(down, name)):
                ctx.log(f'downloading {name}')
                ctx.run(f'download {name}', ['curl', '-sSfL', '-o', os.path.join(down, name),
                                             OXFORD_URL + url])
        clouds = os.path.join(down, 'undist-clouds')
        if not os.path.isdir(clouds):
            ctx.run('unzip oxford', ['unzip', '-q', '-o', os.path.join(down, 'undist-clouds.zip'),
                                     '-d', down])
        ctx.log('converting Oxford Spires')
        if ctx.run('convert oxford', ['python3', os.path.join(SCRIPTS, 'convert.py'), 'oxford',
                                      down, target], record_ok=True):
            shutil.rmtree(clouds, ignore_errors=True)
    if ctx.args.download_reference:
        ref = os.path.join(DATA, 'reference', 'oxford-keble-college')
        os.makedirs(ref, exist_ok=True)
        if not os.path.exists(os.path.join(ref, 'merged-cloud-1cm.pcd')):
            ctx.log('downloading the Oxford Spires TLS map (1.55 GB)')
            ctx.run('download reference', ['curl', '-sSfL', '-o',
                                           os.path.join(ref, 'merged-cloud-1cm.pcd'),
                                           OXFORD_REFERENCE_URL], record_ok=True)
    # Recordings
    for name, (path, settings) in bags().items():
        topic = settings['cloud_topic']
        if topic not in settings['topics']:
            ctx.record(f'convert {name}', 'skipped', message=f'no {topic} in the bag')
            continue
        out = os.path.join(FRAMES, f'{name}.r3vf')
        if not os.path.exists(out):
            ctx.log(f'converting {name}')
            ctx.run(f'convert {name}', ['python3', os.path.join(SCRIPTS, 'convert.py'), 'bag',
                                        path, out, '--cloud', topic,
                                        '--fixed', settings['fixed_frame']], record_ok=True)
        pose = settings.get('ground_truth_topic', '/sim/ground_truth/odom')
        out = os.path.join(FRAMES, f'{name}-gt.r3vf')
        if pose in settings['topics'] and not os.path.exists(out):
            ctx.run(f'convert {name} gt', [
                'python3', os.path.join(SCRIPTS, 'convert.py'), 'bag', path, out, '--cloud', topic,
                '--pose-topic', pose, '--pose-child',
                settings.get('ground_truth_child', 'base_footprint')], record_ok=True)
    # Robots of R5
    robots = os.path.join(CACHE, 'robots')
    shutil.rmtree(robots, ignore_errors=True)
    sources = [
        ('scorpio8', os.path.join(ROBOTS, 'scorpio8', 'scorpio8.urdf.xacro'), []),
        ('scorpio9', os.path.join(ROBOTS, 'description', 'urdf', 'scorpio9.urdf.xacro'),
         ['--package', f'description={os.path.join(ROBOTS, "description")}']),
    ]
    for name, urdf, extra in sources:
        if os.path.exists(urdf):
            ctx.run(f'robot {name}', ['python3', os.path.join(SCRIPTS, 'robot_variants.py'),
                                      urdf, robots, '--name', name, *extra], record_ok=True)
        else:
            ctx.record(f'robot {name}', 'skipped', message=f'{urdf} not mounted')
    sets = frame_sets()
    ctx.log(f'frame files: {", ".join(sets) or "none"}; recordings: '
            f'{", ".join(bags()) or "none"}')
    with open(os.path.join(OUT, 'datasets.json'), 'w') as f:
        json.dump({'frames': sets, 'bags': {n: s for n, (_, s) in bags().items()}}, f, indent=2)


# ---------------------------------------------------------------------------
# Voxelizer (V1-V7)

def vox(ctx, step, rep, name, impl, inp, extra=(), csv=True, dump=None, timeout=3600):
    """One voxbench run: <stage>/<name>-rep<rep>.{csv,json}."""
    out = ctx.dir()
    base = os.path.join(out, f'{name}-rep{rep}')
    cmd = ['voxbench', '--impl', impl, '--input', inp, '--summary', base + '.json',
           '--tag', f'{name} rep {rep}', *extra]
    if csv:
        cmd += ['--csv', base + '.csv']
    if dump:
        cmd += ['--dump', dump]
    ok = ctx.run(step, cmd, timeout=timeout)
    if dump and ok:
        compress_file(dump)
    return ok


def synthetic(ctx, items):
    """`items` (synthetic scenes and sweeps), or none with --no-synthetic."""
    return [] if ctx.args.no_synthetic else items


def impl_args(impl, threads=None, buckets=None):
    if impl == 'mt':
        return ['--threads', str(threads)] if threads else []
    if impl == 'wgpu':
        return ['--buckets', str(buckets or DEFAULT_BUCKETS)]
    return []


def thread_counts(ctx):
    counts = [n for n in [1, 2, 4, 6, 8, 12, 16] if n <= ctx.cpus]
    return counts + ([ctx.cpus] if ctx.cpus not in counts else [])


def real_configs():
    """(label, resolution, buckets, min range) of frame file runs: r3v.yaml
    and the rover."""
    return [('r3v', 0.1, DEFAULT_BUCKETS, 0.0),
            ('rover', ROVER['resolution'], ROVER['buckets'], ROVER['min_range'])]


def v1(ctx):
    points = [1000, 10000] if ctx.quick else [1000, 10000, 100000, 1000000]
    ranges = [16, 64] if ctx.quick else [16, 64, 256]
    frames = ['--frames', '3', '--warmup', '1'] if ctx.quick else ['--frames', '10', '--warmup', '2']
    for rep in range(1, ctx.reps + 1):
        for scenario in synthetic(ctx, ['room', 'cone']):
            for n in points:
                for r in ranges:
                    for impl in ['st', 'mt', 'wgpu']:
                        name = f'{scenario}-p{n}-r{r}-{impl}'
                        vox(ctx, name, rep, name, impl, scenario,
                            ['--points', n, '--range', r, *frames, *impl_args(impl)])
        for set_name, s in perf_sets(ctx).items():
            for label, res, buckets, min_range in real_configs():
                # st at 0.02 m takes seconds a frame, and the node has no st
                for impl in ['st', 'mt', 'wgpu'] if label == 'r3v' else ['mt', 'wgpu']:
                    name = f'{set_name}-{label}-{impl}'
                    vox(ctx, name, rep, name, impl, s['path'],
                        ['--resolution', res, '--min-range', min_range,
                         '--max-frames', ctx.max_frames, *impl_args(impl, buckets=buckets)])


def v2(ctx):
    points = [10000] if ctx.quick else [10000, 100000, 1000000]
    frames = ['--frames', '3', '--warmup', '1'] if ctx.quick else ['--frames', '10', '--warmup', '2']
    for rep in range(1, ctx.reps + 1):
        for scenario in synthetic(ctx, ['room', 'cone']):
            for n in points:
                name = f'{scenario}-p{n}-r64-st'
                vox(ctx, name, rep, name, 'st', scenario, ['--points', n, '--range', 64, *frames])
                for t in thread_counts(ctx):
                    name = f'{scenario}-p{n}-r64-mt{t}'
                    vox(ctx, name, rep, name, 'mt', scenario,
                        ['--points', n, '--range', 64, '--threads', t, *frames])
        for set_name, s in perf_sets(ctx).items():
            real = ['--max-frames', ctx.max_frames]
            vox(ctx, f'{set_name}-st', rep, f'{set_name}-st', 'st', s['path'], real)
            for t in thread_counts(ctx):
                name = f'{set_name}-mt{t}'
                vox(ctx, name, rep, name, 'mt', s['path'], [*real, '--threads', t])


def v3(ctx):
    points = [10000] if ctx.quick else [10000, 100000, 1000000]
    frames = ['--frames', '3', '--warmup', '1'] if ctx.quick else ['--frames', '10', '--warmup', '2']
    for rep in range(1, ctx.reps + 1):
        for compress in ['off', 'on']:
            for impl in ['st', 'mt', 'wgpu']:
                for n in points if synthetic(ctx, ['room']) else []:
                    name = f'room-p{n}-r64-{impl}-compress{compress}'
                    vox(ctx, name, rep, name, impl, 'room',
                        ['--points', n, '--range', 64, '--compress', compress, *frames,
                         *impl_args(impl)])
                for set_name, s in perf_sets(ctx).items():
                    name = f'{set_name}-{impl}-compress{compress}'
                    vox(ctx, name, rep, name, impl, s['path'],
                        ['--compress', compress, '--max-frames', ctx.max_frames,
                         *impl_args(impl)])


def v4(ctx):
    """Dropped voxels of the wgpu hashmap over whole recordings (once)."""
    sizes = {0.1: [1 << 13, 1 << 15, 1 << 17, 1 << 19],
             0.02: [1 << 17, 1 << 18, 1 << 19, 1 << 20, 1 << 21]}
    if ctx.quick:
        sizes = {0.1: [1 << 13, 1 << 17]}
    max_frames = ctx.max_frames if ctx.quick else ctx.args.v4_frames
    for set_name, s in perf_sets(ctx).items():
        for res, bucket_list in sizes.items():
            for buckets in bucket_list:
                name = f'{set_name}-res{res}-b{buckets}'
                out = ctx.dir()
                vox(ctx, name, 1, name, 'wgpu', s['path'],
                    ['--resolution', res, '--buckets', buckets, '--max-frames', max_frames,
                     '--checkpoint', 25 if ctx.quick else 50,
                     '--checkpoint-csv', os.path.join(out, f'{name}-checkpoints.csv')],
                    timeout=4 * 3600)


def v5(ctx):
    resolutions = [0.1, 0.2] if ctx.quick else [0.02, 0.05, 0.1, 0.2]
    for rep in range(1, ctx.reps + 1):
        for set_name, s in perf_sets(ctx).items():
            for res in resolutions:
                for impl in ['mt', 'wgpu']:
                    name = f'{set_name}-res{res}-{impl}'
                    vox(ctx, name, rep, name, impl, s['path'],
                        ['--resolution', res, '--max-frames', ctx.max_frames,
                         *impl_args(impl, buckets=BUCKETS[res])])
    # Maps of whole recordings for the quality analysis
    maps = ctx.dir('maps')
    for set_name, s in quality_sets(ctx).items():
        for res in resolutions:
            name = f'{set_name}-res{res}-full'
            vox(ctx, name, 1, name, 'mt', s['path'],
                ['--resolution', res, '--max-frames', ctx.max_frames if ctx.quick else 0],
                dump=os.path.join(maps, f'{name}.ply'), timeout=4 * 3600)


def v6_configs(ctx):
    """One parameter at a time around the defaults of r3v.yaml."""
    configs = [('default', [])]
    sweeps = {
        'target': [1, 4, 8], 'hit': [0, 2, 4], 'construct': [1, 4, 8], 'destroy': [1],
        'max-value': [5, 20, 64], 'noise': [0.01, 0.02, 0.05, 0.1],
    }
    if ctx.quick:
        sweeps = {'target': [4], 'noise': [0.05]}
    for key, values in sweeps.items():
        for value in values:
            configs.append((f'{key}{value}', [f'--{key}', value]))
    return configs


def v6(ctx):
    maps = ctx.dir('maps')
    for name, extra in v6_configs(ctx):
        # Removal of an obstacle that left
        vox(ctx, f'vanish-{name}', 1, f'vanish-{name}', 'mt', 'vanish',
            ['--points', 20000, '--range', 64, *extra])
        for set_name, s in quality_sets(ctx).items():
            run = f'{set_name}-{name}'
            vox(ctx, run, 1, run, 'mt', s['path'],
                ['--max-frames', ctx.max_frames if ctx.quick else 0, *extra],
                dump=os.path.join(maps, f'{run}.ply'), timeout=4 * 3600)


def oct_run(ctx, step, name, rep, path, res, max_frames, dump=None):
    out = ctx.dir()
    base = os.path.join(out, f'{name}-rep{rep}')
    cmd = ['octobench', path, '--resolution', res, '--max-frames', max_frames,
           '--csv', base + '.csv', '--summary', base + '.json', '--tag', name]
    if dump:
        cmd += ['--dump', dump]
    if ctx.run(step, cmd, timeout=6 * 3600) and dump:
        compress_file(dump)


def v7(ctx):
    resolutions = [0.1] if ctx.quick else [0.05, 0.1, 0.2]
    # OctoMap takes about a second per Oxford frame: fewer frames and repetitions
    frames = min(ctx.max_frames, 50)
    for rep in range(1, min(ctx.reps, 3) + 1):
        for set_name, s in perf_sets(ctx).items():
            for res in resolutions:
                name = f'{set_name}-res{res}-octomap'
                oct_run(ctx, name, name, rep, s['path'], res, frames)
    maps = ctx.dir('maps')
    for set_name, s in quality_sets(ctx).items():
        name = f'{set_name}-res0.1-octomap-full'
        oct_run(ctx, name, name, 1, s['path'], 0.1, ctx.max_frames if ctx.quick else 0,
                dump=os.path.join(maps, f'{name}.ply'))


# ---------------------------------------------------------------------------
# Renderer (R1-R6)

def scenes(ctx):
    """(name, renderbench arguments) of the scenes: the synthetic terrain and
    maps of the frame files (built once, cached)."""
    found = [('terrain', ['--scene', 'terrain'])] if synthetic(ctx, ['terrain']) else []
    cache = os.path.join(CACHE, 'scenes')
    os.makedirs(cache, exist_ok=True)
    for set_name, s in perf_sets(ctx).items():
        res = 0.1
        frames = ctx.max_frames if ctx.quick else 0
        found.append((f'{set_name}-res{res}',
                      ['--scene', s['path'], '--resolution', res, '--max-frames', frames,
                       '--scene-cache', scene_cache(s['path'], res, frames)]))
    return found


def scene_cache(path, res, frames):
    """Voxel groups of a frame file map, kept in the cache volume: the name
    holds what they depend on."""
    cache = os.path.join(CACHE, 'scenes')
    os.makedirs(cache, exist_ok=True)
    name = os.path.basename(path)[:-len('.r3vf')]
    return os.path.join(cache, f'{name}-{os.path.getsize(path)}-res{res}-f{frames}.groups')


def ren(ctx, step, rep, name, extra, env=None, csv=True):
    out = ctx.dir()
    base = os.path.join(out, f'{name}-rep{rep}')
    cmd = ['renderbench', '--summary', base + '.json', '--tag', f'{name} rep {rep}', *extra]
    if csv:
        cmd += ['--csv', base + '.csv']
    return ctx.run(step, cmd, env=env, timeout=3 * 3600)


def r1(ctx):
    for rep in range(1, ctx.reps + 1):
        for scene, scene_args in scenes(ctx):
            for mode in ['greedy', 'mc']:
                for threads in [1, ctx.cpus]:
                    name = f'{scene}-{mode}-t{threads}'
                    ren(ctx, name, rep, name,
                        ['--task', 'tesselate', '--mode', mode, *scene_args],
                        env={'RAYON_NUM_THREADS': str(threads)}, csv=False)


def r2(ctx):
    counts = [10, 1000] if ctx.quick else [10, 100, 1000, 10000, 100000]
    frames = 5 if ctx.quick else 50
    for rep in range(1, ctx.reps + 1):
        for scene, scene_args in synthetic(ctx, scenes(ctx)[:2]):
            for mode in ['greedy', 'mc']:
                for k in counts:
                    name = f'{scene}-{mode}-k{k}'
                    ren(ctx, name, rep, name,
                        ['--task', 'updates', '--mode', mode, '--updates', k,
                         '--update-frames', frames, *scene_args])
        for set_name, s in perf_sets(ctx).items():
            for mode in ['greedy', 'mc']:
                name = f'replay-{set_name}-{mode}'
                ren(ctx, name, rep, name,
                    ['--task', 'replay', '--scene', s['path'], '--mode', mode,
                     '--max-frames', ctx.max_frames])


def render_args(ctx):
    return ['--frames', 10 if ctx.quick else 60, '--warmup', 2 if ctx.quick else 5]


def r3(ctx):
    sizes = [(640, 360), (1280, 720)] if ctx.quick else [
        (640, 360), (720, 480), (960, 540), (1280, 720), (1600, 900), (1920, 1080)]
    for rep in range(1, ctx.reps + 1):
        for scene, scene_args in scenes(ctx)[:2]:
            for mode in ['greedy', 'mc']:
                for w, h in sizes:
                    name = f'{scene}-{mode}-{w}x{h}'
                    ren(ctx, name, rep, name,
                        ['--task', 'render', '--mode', mode, '--width', w, '--height', h,
                         '--distance', 30, *render_args(ctx), *scene_args])


def r4(ctx):
    for rep in range(1, ctx.reps + 1):
        for scene, scene_args in scenes(ctx):
            # As benches/frustum_culling.rs for the terrain, rover-like for maps
            cameras = [(6, 15), (32, 30), (180, 60)] if scene == 'terrain' else [
                (5, 30), (20, 30), (50, 30), (100, 45)]
            if ctx.quick:
                cameras = cameras[:2]
            for mode in ['greedy', 'mc']:
                for distance, pitch in cameras:
                    for culling in ['on', 'off']:
                        name = f'{scene}-{mode}-d{distance}-cull{culling}'
                        ren(ctx, name, rep, name,
                            ['--task', 'render', '--mode', mode, '--distance', distance,
                             '--pitch', pitch, '--culling', culling, *render_args(ctx),
                             *scene_args])


def r5(ctx):
    variants = sorted(glob.glob(os.path.join(CACHE, 'robots', '*.urdf')))
    if not variants:
        ctx.record('robots', 'skipped', message='no robot mounted at /robots (see README)')
        return
    for rep in range(1, ctx.reps + 1):
        cases = [('none', [])] + [(os.path.basename(v)[:-len('.urdf')], ['--robot', v])
                                  for v in variants]
        for robot, robot_args in cases:
            name = f'terrain-{robot}'
            ren(ctx, name, rep, name,
                ['--task', 'render', '--scene', 'terrain', '--distance', 6, '--pitch', 25,
                 *render_args(ctx), *robot_args])


def r6(ctx):
    meshes = ctx.dir('meshes')
    resolutions = [0.1] if ctx.quick else [0.05, 0.1]
    for set_name, s in quality_sets(ctx).items():
        for res in resolutions:
            for mode in ['greedy', 'mc']:
                name = f'{set_name}-res{res}-{mode}'
                path = os.path.join(meshes, f'{name}.ply')
                if ren(ctx, name, 1, name,
                       ['--task', 'export', '--scene', s['path'], '--resolution', res,
                        '--mode', mode, '--max-frames', ctx.max_frames if ctx.quick else 0,
                        '--scene-cache',
                        scene_cache(s['path'], res, ctx.max_frames if ctx.quick else 0),
                        '--export', path], csv=False):
                    compress_file(path)


# ---------------------------------------------------------------------------
# System (S1-S3)

ROVER_CONFIG = os.path.join(EXP, 'config', 'rover.yaml')
QOS_OVERRIDES = {
    '/tf_static': {'history': 'keep_all', 'reliability': 'reliable',
                   'durability': 'transient_local'},
    '/robot_description': {'history': 'keep_last', 'depth': 1, 'reliability': 'reliable',
                           'durability': 'transient_local'},
}


def system_config(path, settings, voxelizer=None, renderer=None):
    """config/rover.yaml with the recording's cloud topic and frame and the
    given overrides (nested dicts) of the two nodes."""
    with open(ROVER_CONFIG) as f:
        config = yaml.safe_load(f)

    def merge(into, new):
        for key, value in new.items():
            if isinstance(value, dict):
                merge(into.setdefault(key, {}), value)
            else:
                into[key] = value

    config['/**']['ros__parameters']['fixed_frame'] = settings['fixed_frame']
    vox_params = config['/**/r3v_voxelizer']['ros__parameters']
    vox_params['point_clouds']['lidar']['topic'] = settings['cloud_topic']
    ren_params = config['/**/r3v_renderer']['ros__parameters']
    if os.path.isdir(os.path.join(ROBOTS, 'description')):
        ren_params['robot_description']['package_paths'] = [ROBOTS]
    merge(vox_params, voxelizer or {})
    merge(ren_params, renderer or {})
    with open(path, 'w') as f:
        yaml.safe_dump(config, f, sort_keys=False)


class Processes:
    """Processes of one system run, stopped together with SIGINT."""

    def __init__(self, ctx, out):
        self.ctx = ctx
        self.out = out
        self.procs = []

    def start(self, name, cmd):
        log = open(os.path.join(self.out, f'{name}.log'), 'w')
        proc = subprocess.Popen([str(c) for c in cmd], stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        self.procs.append((name, proc, log))
        return proc

    def stop(self):
        for name, proc, log in reversed(self.procs):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
            log.close()


def play_bag(ctx, procs, path, duration):
    qos = os.path.join(CACHE, 'qos-overrides.yaml')
    with open(qos, 'w') as f:
        yaml.safe_dump(QOS_OVERRIDES, f)
    play = procs.start('play', ['ros2', 'bag', 'play', path, '--qos-profile-overrides-path', qos,
                                '--disable-keyboard-controls'])
    try:
        play.wait(timeout=duration)
    except subprocess.TimeoutExpired:
        pass


def system_run(ctx, step, out, bag, settings, nodes, config, probe_args, duration,
               compression='none', downsampled='zstd'):
    """Starts the nodes, the probe and the recording; stops all after the
    recording or `duration` seconds."""
    os.makedirs(out, exist_ok=True)
    procs = Processes(ctx, out)
    start = time.time()
    try:
        procs.start('nodes', ['ros2', 'launch', os.path.join(EXP, 'launch', 'system.launch.py'),
                              f'config:={config}', f'nodes:={nodes}',
                              f'compression:={compression}',
                              f'downsampled_compression:={downsampled}'])
        time.sleep(5)
        procs.start('probe', ['python3', os.path.join(SCRIPTS, 'probe.py'), '--out', out,
                              '--proc', 'component_container', '--proc', 'r3v_voxelizer_node',
                              '--proc', 'r3v_renderer_node', *probe_args])
        time.sleep(2)
        play_bag(ctx, procs, bag, duration)
        time.sleep(3)
    finally:
        procs.stop()
    with open(os.path.join(out, 'nodes.log'), errors='replace') as f:
        log = f.read()
    failed = 'point clouds are dropped' in log or 'process has died' in log
    ctx.record(step, 'failed' if failed else 'ok', time.time() - start,
               'see nodes.log' if failed else '')
    return not failed


def s_duration(ctx):
    return 15 if ctx.quick else ctx.args.system_seconds


def s1(ctx):
    recordings = bags(system=True)
    if not recordings:
        ctx.record('recordings', 'skipped', message='no recording in /data/bags')
        return
    sizes = [(720, 480)] if ctx.quick else [(720, 480), (1280, 720)]
    for rep in range(1, ctx.reps + 1):
        for bag_name, (path, settings) in recordings.items():
            for w, h in sizes:
                for mc in [False, True]:
                    name = f'{bag_name}-{w}x{h}-{"mc" if mc else "greedy"}'
                    out = ctx.dir(f'{name}-rep{rep}')
                    config = os.path.join(out, 'config.yaml')
                    renderer = {'output': {'width': w, 'height': h, 'lazy': True},
                                'voxels': {'marching_cubes': mc}}
                    system_config(config, settings, renderer=renderer)
                    probe = ['--cloud', settings['cloud_topic'], '--image', '/r3v/image']
                    if rep == 1 and not mc:
                        # 30 s of lossless frames for S2's H.264 comparison
                        probe += ['--video', os.path.join(out, 'image.mkv'),
                                  '--video-fps', 15, '--video-max-frames', 15 * 30]
                    if not system_run(ctx, name, out, path, settings, 'both', config, probe,
                                      s_duration(ctx)):
                        # The GPU voxelizer may not fit next to the renderer: CPU instead
                        system_config(config, settings, renderer=renderer,
                                      voxelizer={'voxelizer': {'backend': 'multi_threaded'}})
                        ctx.log(f'{name}: retrying with the multi_threaded voxelizer')
                        system_run(ctx, f'{name} multi_threaded', out, path, settings, 'both',
                                   config, probe, s_duration(ctx))


def s2(ctx):
    recordings = bags(system=True)
    if not recordings:
        ctx.record('recordings', 'skipped', message='no recording in /data/bags')
    compressions = [('none', 0), ('zstd', 1)] if ctx.quick else [
        ('none', 0), ('zstd', 1), ('zstd', 3), ('zstd', 9), ('zstd', 19)]
    rates = [15] if ctx.quick else [5, 10, 15, 30]
    for bag_name, (path, settings) in recordings.items():
        for compression, level in compressions:
            for rate in rates:
                name = f'{bag_name}-{compression}{level or ""}-rate{rate}'
                out = ctx.dir(name)
                config = os.path.join(out, 'config.yaml')
                stream = {'voxel_stream': {'rate': float(rate), 'compression_level': level,
                                           'downsampled_compression_level': level}}
                system_config(config, settings, voxelizer=stream)
                system_run(ctx, name, out, path, settings, 'voxelizer', config,
                           ['--cloud', settings['cloud_topic'], '--voxels', '/r3v/voxels',
                            '--voxels', '/r3v/voxels_downsampled'],
                           min(s_duration(ctx), 60), compression=compression,
                           downsampled=compression)
    # The rendered images as H.264, from the lossless videos S1 recorded
    videos = sorted(glob.glob(os.path.join(OUT, 'S1', '*-rep1', 'image.mkv')))
    encodings = [('crf23', ['-crf', '23'])] if ctx.quick else [
        ('crf18', ['-crf', '18']), ('crf23', ['-crf', '23']), ('crf28', ['-crf', '28']),
        ('cbr1600k', ['-b:v', '1600k', '-maxrate', '1600k', '-bufsize', '800k'])]
    for video in videos:
        run = os.path.basename(os.path.dirname(video))
        out = ctx.dir('h264', run)
        for label, rate in encodings:
            encoded = os.path.join(out, f'{label}.mp4')
            if not ctx.run(f'h264 {run} {label}', [
                    'ffmpeg', '-loglevel', 'error', '-y', '-i', video, '-c:v', 'libx264',
                    '-preset', 'veryfast', '-tune', 'zerolatency', '-pix_fmt', 'yuv420p', *rate,
                    encoded]):
                continue
            ctx.run(f'quality {run} {label}', [
                'ffmpeg', '-loglevel', 'error', '-i', encoded, '-i', video, '-lavfi',
                f'[0:v][1:v]psnr=stats_file={out}/{label}-psnr.log;'
                f'[0:v][1:v]ssim=stats_file={out}/{label}-ssim.log', '-f', 'null', '-'])
        with open(os.path.join(out, 'sizes.json'), 'w') as f:
            json.dump({os.path.basename(p): os.path.getsize(p)
                       for p in glob.glob(os.path.join(out, '*.mp4')) + [video]}, f, indent=2)
        if not ctx.args.keep_video:
            os.remove(video)


def s3(ctx):
    role = ctx.args.role
    out = ctx.dir()
    if not role:
        with open(os.path.join(out, 'README.txt'), 'w') as f:
            f.write('Delay from a point cloud to the image showing it, both nodes on one machine:\n'
                    'S1 holds the data. probe messages.csv: arrival of every cloud (stamp_ns),\n'
                    'arrival of every image; nodes.log: "Published the voxel map image stamped X\n'
                    'ns, voxels stamped Y ns" links an image to the newest cloud it shows.\n'
                    'The renderer on another machine: run.sh --only S3 --role rover|station.\n')
        ctx.record('local', 'ok', message='uses the S1 runs')
        return
    recordings = bags(system=True)
    duration = s_duration(ctx)
    for bag_name, (path, settings) in recordings.items():
        name = f'{bag_name}-{role}'
        run_out = ctx.dir(name)
        config = os.path.join(run_out, 'config.yaml')
        system_config(config, settings, renderer={'output': {'lazy': True}})
        if role == 'rover':
            # Voxelizer and the recording here; the stream goes out zstd
            system_run(ctx, name, run_out, path, settings, 'voxelizer', config,
                       ['--cloud', settings['cloud_topic']], duration, compression='zstd')
        else:
            procs = Processes(ctx, run_out)
            start = time.time()
            try:
                procs.start('nodes', ['ros2', 'launch',
                                      os.path.join(EXP, 'launch', 'system.launch.py'),
                                      f'config:={config}', 'nodes:=renderer'])
                procs.start('probe', ['python3', os.path.join(SCRIPTS, 'probe.py'), '--out',
                                      run_out, '--image', '/r3v/image', '--proc',
                                      'r3v_renderer_node'])
                ctx.log(f'station: listening {duration + 60} s, start the rover side now')
                time.sleep(duration + 60)
            finally:
                procs.stop()
            ctx.record(name, 'ok', time.time() - start)


RUNNERS = {'prepare': prepare, 'V1': v1, 'V2': v2, 'V3': v3, 'V4': v4, 'V5': v5, 'V6': v6,
           'V7': v7, 'R1': r1, 'R2': r2, 'R3': r3, 'R4': r4, 'R5': r5, 'R6': r6, 'S1': s1,
           'S2': s2, 'S3': s3}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--only', help='comma separated stages')
    parser.add_argument('--skip', help='comma separated stages')
    parser.add_argument('--quick', action='store_true', help='small sweeps, to test the setup')
    parser.add_argument('--reps', type=int, help='repetitions [5, --quick 1]')
    parser.add_argument('--max-frames', type=int,
                        help='frames of performance runs on frame files [300, --quick 30]')
    parser.add_argument('--v4-frames', type=int, default=0,
                        help='frames of the V4 runs, 0 for whole recordings [0]')
    parser.add_argument('--system-seconds', type=int, default=120,
                        help='longest system run (S1-S3) [120]')
    parser.add_argument('--no-download', action='store_true')
    parser.add_argument('--no-synthetic', action='store_true',
                        help='skip the synthetic scenes (room, cone, terrain, update sweeps): '
                             'only the frame files and recordings')
    parser.add_argument('--download-reference', action='store_true')
    parser.add_argument('--keep-video', action='store_true',
                        help='keep the lossless videos of S1 after S2 encoded them')
    parser.add_argument('--role', choices=['rover', 'station'],
                        help='S3 with the renderer on another machine')
    parser.add_argument('--resume', action='store_true',
                        help='the results directory holds an earlier run: the stages run again '
                             'and their old results move to superseded/')
    args = parser.parse_args()

    stages = args.only.split(',') if args.only else list(STAGES)
    skip = args.skip.split(',') if args.skip else []
    unknown = [s for s in stages + skip if s not in STAGES]
    if unknown:
        sys.exit(f'unknown stages: {", ".join(unknown)}')
    # Frame files come from prepare; it runs whenever their stages do
    if 'prepare' not in stages and 'prepare' not in skip:
        stages.insert(0, 'prepare')
    ctx = Context(args)
    ctx.log(f'stages {",".join(s for s in stages if s not in skip)}, {ctx.reps} repetitions, '
            f'{ctx.max_frames} frames per run, {ctx.cpus} CPUs')
    for stage in stages:
        if stage in skip:
            continue
        ctx.stage = stage
        if args.resume and stage != 'prepare':
            ctx.supersede(stage)
        start = time.time()
        ctx.log('start')
        try:
            RUNNERS[stage](ctx)
            ctx.record('stage', 'done', time.time() - start)
        except Exception as e:  # noqa: BLE001 - one stage failing must not stop the rest
            ctx.record('stage', 'error', time.time() - start, repr(e))
            ctx.log(f'error: {e!r}')
        ctx.log(f'done in {time.time() - start:.0f} s')


if __name__ == '__main__':
    main()
