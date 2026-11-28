#!/usr/bin/env python3
"""Map quality (V5, V6, V7 maps and R6 meshes) against the reference: the
terrain mesh of the Gazebo world and the TLS map of Oxford Spires.

Accuracy: distance of every map point (voxel center, or a sample of the mesh
surface) to the reference; completeness: distance of every reference point to
the map. Precision/recall/F1 at 5 and 10 cm, as Oxford Spires reports them.
Both sides are limited to the area the rover saw: within RADIUS m (horizontal)
of the sensor positions, and the map to the reference's footprint (1 m cells).
"""

import glob
import json
import os
import re
import struct
import subprocess
import sys
import time

import numpy as np
from scipy.spatial import cKDTree

from common import DATA, LAPTOP, OUT, write_table

RADIUS = 10.0
# Gazebo: the maps lie a constant 5 cm below the terrain mesh (median signed
# distance of the 0.02 m map, no tilt left): the ground truth pose versus the
# sensor frame, not the voxelizer. Removed before the comparison.
Z_OFFSET = {'gazebo': 0.050, 'oxford': 0.0}
TAUS = [0.05, 0.10]
REF_STEP = 0.02  # spacing of the reference points
CACHE = os.path.join(OUT, 'cache')
os.makedirs(CACHE, exist_ok=True)


def log(msg):
    print(f'[{time.strftime("%H:%M:%S")}] {msg}', flush=True)


# ---------------------------------------------------------------------------
# Readers

def read_bytes(path):
    if path.endswith('.zst'):
        return subprocess.run(['zstd', '-dc', path], check=True, capture_output=True).stdout
    with open(path, 'rb') as f:
        return f.read()


def read_ply(path):
    """(vertices Nx3 float32, triangles or None): voxel dumps have vertices
    only, meshes repeat 3 vertices per triangle."""
    b = read_bytes(path)
    end = b.index(b'end_header\n') + len(b'end_header\n')
    header = b[:end].decode()
    n = int(re.search(r'element vertex (\d+)', header).group(1))
    v = np.frombuffer(b, dtype='<f4', count=n * 3, offset=end).reshape(-1, 3)
    faces = re.search(r'element face (\d+)', header)
    return v, (v.reshape(-1, 3, 3) if faces else None)


def sensor_positions(path):
    """Sensor positions of a frame file (.r3vf)."""
    out = []
    with open(path, 'rb') as f:
        assert f.read(4) == b'R3VF'
        f.read(8)
        while True:
            head = f.read(24)
            if len(head) < 24:
                break
            _, x, y, z, n = struct.unpack('<Q3fI', head)
            out.append((x, y, z))
            f.seek(n * 12, 1)
    return np.array(out, dtype=np.float64)


def triangle_areas(tri, chunk=2_000_000):
    out = np.empty(len(tri))
    for i in range(0, len(tri), chunk):
        t = tri[i:i + chunk].astype(np.float64)
        out[i:i + chunk] = 0.5 * np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]),
                                                axis=1)
    return out


def sample_triangles(tri, step, rng, chunk=2_000_000):
    """Points on the triangles, about one per step^2 of area."""
    parts = []
    for i in range(0, len(tri), chunk):
        t = tri[i:i + chunk].astype(np.float64)
        area = 0.5 * np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1)
        count = rng.poisson(area / step ** 2)
        idx = np.repeat(np.arange(len(t)), count)
        u = rng.random(len(idx))
        v = rng.random(len(idx))
        flip = u + v > 1
        u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
        tt = t[idx]
        parts.append((tt[:, 0] + u[:, None] * (tt[:, 1] - tt[:, 0])
                      + v[:, None] * (tt[:, 2] - tt[:, 0])).astype(np.float32))
    return np.concatenate(parts) if parts else np.zeros((0, 3), np.float32)


def glb_triangles(path):
    b = read_bytes(path)
    off = 12
    chunks = []
    while off < len(b):
        n, _ = struct.unpack('<II', b[off:off + 8])
        chunks.append(b[off + 8:off + 8 + n])
        off += 8 + n
    js = json.loads(chunks[0])
    binary = chunks[1]
    prim = js['meshes'][0]['primitives'][0]

    def accessor(i):
        a = js['accessors'][i]
        view = js['bufferViews'][a['bufferView']]
        dtype = {5126: '<f4', 5125: '<u4', 5123: '<u2'}[a['componentType']]
        width = {'VEC3': 3, 'SCALAR': 1}[a['type']]
        start = view.get('byteOffset', 0) + a.get('byteOffset', 0)
        return np.frombuffer(binary, dtype=dtype, count=a['count'] * width,
                             offset=start).reshape(-1, width)

    pos = accessor(prim['attributes']['POSITION']).astype(np.float64)
    idx = accessor(prim['indices']).reshape(-1, 3)
    return pos[idx]


def rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch),
                              np.cos(yaw), np.sin(yaw))
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


# ---------------------------------------------------------------------------
# References (cached as .npy)

def near_trajectory(points, traj, radius):
    tree = cKDTree(traj[:, :2])
    d, _ = tree.query(points[:, :2], k=1, distance_upper_bound=radius, workers=-1)
    return np.isfinite(d)


def cell_keys(points, cell):
    k = np.floor(points[:, :2] / cell).astype(np.int64) + (1 << 20)
    return k[:, 0] * (1 << 21) + k[:, 1]


def footprint(points, cell=1.0):
    return np.unique(cell_keys(points, cell)), cell


def in_footprint(points, fp):
    cells, cell = fp
    return np.isin(cell_keys(points, cell), cells)


def grid_downsample(points, step):
    k = np.floor(points / step).astype(np.int64) + (1 << 20)
    key = (k[:, 0] << 42) + (k[:, 1] << 21) + k[:, 2]
    _, first = np.unique(key, return_index=True)
    return points[np.sort(first)]


def reference(name):
    path = os.path.join(CACHE, f'ref-{name}.npy')
    if os.path.exists(path):
        return np.load(path)
    rng = np.random.default_rng(1)
    if name == 'gazebo':
        ref_dir = os.path.join(DATA, 'reference', 'gazebo-erc2026')
        tri = glb_triangles(os.path.join(ref_dir, 'meshes', 'erc2026_visual.glb'))
        # <include> pose of worlds/erc2026.sdf
        r = rotation(0.02354, -0.01055, 0.0)
        tri = tri @ r.T + np.array([0, 0, -0.0524])
        pts = sample_triangles(tri, REF_STEP, rng)
        traj = sensor_positions(os.path.join(DATA, 'frames', 'gazebo-erc2026-gt.r3vf'))
    else:
        pcd = os.path.join(DATA, 'reference', 'oxford-keble-college', 'merged-cloud-1cm.pcd')
        with open(pcd, 'rb') as f:
            head = b''
            while not head.endswith(b'DATA binary\n'):
                head += f.readline()
        n = int(re.search(rb'POINTS (\d+)', head).group(1))
        dtype = np.dtype([('i', '<f4'), ('rgb', '<f4'), ('x', '<f4'), ('y', '<f4'),
                          ('z', '<f4'), ('pad', 'u1', 4)])
        mm = np.memmap(pcd, dtype=dtype, mode='r', offset=len(head), shape=(n,))
        traj = sensor_positions(os.path.join(DATA, 'frames', 'oxford-keble-03.r3vf'))
        lo, hi = traj[:, :2].min(0) - RADIUS, traj[:, :2].max(0) + RADIUS
        parts = []
        for start in range(0, n, 8_000_000):
            c = mm[start:start + 8_000_000]
            xyz = np.stack([c['x'], c['y'], c['z']], axis=1).astype(np.float64)
            keep = np.all((xyz[:, :2] >= lo) & (xyz[:, :2] <= hi), axis=1)
            parts.append(xyz[keep])
        pts = grid_downsample(np.concatenate(parts), REF_STEP)
    pts = pts[near_trajectory(pts, traj, RADIUS)]
    np.save(path, pts)
    np.save(os.path.join(CACHE, f'traj-{name}.npy'), traj)
    return pts


_trees = {}


def ref_tree(name):
    if name not in _trees:
        pts = reference(name)
        _trees[name] = (pts, cKDTree(pts), footprint(pts),
                        np.load(os.path.join(CACHE, f'traj-{name}.npy')))
    return _trees[name]


# ---------------------------------------------------------------------------

def evaluate(ref_name, points):
    ref, tree, fp, traj = ref_tree(ref_name)
    points = points.astype(np.float64)
    points[:, 2] += Z_OFFSET[ref_name]
    points = points[near_trajectory(points, traj, RADIUS)]
    points = points[in_footprint(points, fp)]
    if not len(points):
        return None
    acc, _ = tree.query(points, k=1, workers=-1)
    comp, _ = cKDTree(points).query(ref, k=1, workers=-1)
    out = {'map_points': len(points), 'ref_points': len(ref),
           'acc_median': float(np.median(acc)), 'acc_mean': float(np.mean(acc)),
           'comp_median': float(np.median(comp)), 'comp_mean': float(np.mean(comp))}
    for tau in TAUS:
        p = float(np.mean(acc < tau))
        r = float(np.mean(comp < tau))
        out[f'p{int(tau * 100)}'] = p
        out[f'r{int(tau * 100)}'] = r
        out[f'f{int(tau * 100)}'] = 2 * p * r / (p + r) if p + r else 0.0
    return out


def jobs(result_dir):
    """(group, name, reference, path, is_mesh) of every map and mesh."""
    found = []
    for path in sorted(glob.glob(os.path.join(result_dir, 'V5', 'maps', '*.ply.zst'))):
        found.append(('V5', path))
    for path in sorted(glob.glob(os.path.join(result_dir, 'V6', 'maps', '*.ply.zst'))):
        found.append(('V6', path))
    for path in sorted(glob.glob(os.path.join(result_dir, 'V7', 'maps', '*.ply.zst'))):
        found.append(('V7', path))
    for path in sorted(glob.glob(os.path.join(result_dir, 'R6', 'meshes', '*.ply.zst'))):
        found.append(('R6', path))
    out = []
    for group, path in found:
        name = os.path.basename(path)[:-len('.ply.zst')]
        ref = 'gazebo' if name.startswith('gazebo') else 'oxford'
        out.append((group, name, ref, path))
    return out


def main():
    only = sys.argv[1:]
    result_path = os.path.join(OUT, 'quality.json')
    results = json.load(open(result_path)) if os.path.exists(result_path) else {}
    rng = np.random.default_rng(2)
    todo = [j for j in jobs(LAPTOP) if (not only or j[0] in only or j[1] in only)]
    # Gazebo first (small), then Oxford
    todo.sort(key=lambda j: (j[2] != 'gazebo', j[0], j[1]))
    for group, name, ref, path in todo:
        key = f'{group}/{name}'
        if key in results:
            continue
        log(f'{key}')
        v, tri = read_ply(path)
        if tri is not None:
            # Mesh: only the triangles near the trajectory (the rest is cut
            # anyway), sampled at 1 cm (coarser if that gives over 10M points)
            _, _, fp, traj = ref_tree(ref)
            keep = np.zeros(len(tri), dtype=bool)
            for i in range(0, len(tri), 2_000_000):
                c = tri[i:i + 2_000_000].mean(axis=1).astype(np.float64)
                keep[i:i + 2_000_000] = near_trajectory(c, traj, RADIUS + 0.5) & in_footprint(c, fp)
            tri = tri[keep]
            area = triangle_areas(tri).sum()
            step = max(0.01, float(np.sqrt(area / 10e6)))
            log(f'  {len(tri)} triangles near the trajectory, {area:.0f} m2, sampled every {step * 100:.1f} cm')
            v = sample_triangles(tri, step, rng)
            del tri
        res = evaluate(ref, v)
        if res is None:
            continue
        res.update({'group': group, 'name': name, 'reference': ref})
        results[key] = res
        json.dump(results, open(result_path, 'w'), indent=1)
        log(f'  F1@5cm {res["f5"]:.3f} F1@10cm {res["f10"]:.3f} acc {res["acc_median"]:.3f} '
            f'comp {res["comp_median"]:.3f} ({res["map_points"]} / {res["ref_points"]})')
    rows = []
    for key, r in sorted(results.items()):
        rows.append([r['group'], r['name'], r['reference'], r['map_points'], r['ref_points'],
                     r['acc_median'], r['comp_median'], r['p5'], r['r5'], r['f5'], r['p10'],
                     r['r10'], r['f10']])
    write_table('quality', ['group', 'name', 'reference', 'map_points', 'ref_points',
                            'acc_median_m', 'comp_median_m', 'p5', 'r5', 'f5', 'p10', 'r10',
                            'f10'], rows)


if __name__ == '__main__':
    main()
