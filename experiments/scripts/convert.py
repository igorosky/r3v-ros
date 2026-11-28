#!/usr/bin/env python3
"""Point clouds to frame files (.r3vf) for voxbench, renderbench and octobench.

  convert.py bag BAG OUT.r3vf --cloud TOPIC [--fixed map]
      Every cloud of TOPIC put into the fixed frame through the TF of the bag,
      as r3v_voxelizer_node does it; the sensor is the cloud's frame origin.
  convert.py bag BAG OUT.r3vf --cloud TOPIC --pose-topic /sim/ground_truth/odom
             --pose-child base_footprint
      The same with ground truth poses: the cloud goes through the TF of the
      bag only up to --pose-child, then through the interpolated pose, into
      the pose topic's frame.
  convert.py oxford DIR OUT.r3vf
      Oxford Spires: DIR holds gt-tum.txt and the cloud_<sec>_<nsec>.pcd of
      processed/vilens-slam/undist-clouds (base frame).

A frame file is b'R3VF', u32 version 1, u32 0, then per frame: u64 stamp in
ns, 3 x f32 sensor position, u32 point count, points as 4 x f32 (x, y, z,
intensity), little endian, all in the fixed frame (ROS axes). OUT.json next to
it describes the file.
"""

import argparse
import bisect
import datetime
import json
import os
import re
import struct
import sys

import numpy as np

MAGIC = b'R3VF'


class FrameWriter:
    def __init__(self, path):
        self.path = path
        self.file = open(path + '.part', 'wb')
        self.file.write(MAGIC + struct.pack('<II', 1, 0))
        self.counts = []
        self.stamps = []

    def write(self, stamp_ns, sensor, points):
        points = np.ascontiguousarray(points, dtype='<f4')
        self.file.write(struct.pack('<Q3fI', int(stamp_ns), *map(float, sensor), len(points)))
        self.file.write(points.tobytes())
        self.counts.append(len(points))
        self.stamps.append(int(stamp_ns))

    def close(self, info):
        self.file.close()
        os.replace(self.path + '.part', self.path)
        counts = self.counts or [0]
        info.update({
            'frames': len(self.counts),
            'points_mean': float(np.mean(counts)),
            'points_max': int(np.max(counts)),
            'duration_s': (self.stamps[-1] - self.stamps[0]) / 1e9 if self.stamps else 0.0,
            'created': datetime.datetime.now().isoformat(timespec='seconds'),
        })
        with open(os.path.splitext(self.path)[0] + '.json', 'w') as f:
            json.dump(info, f, indent=2)
        print(f'{self.path}: {info["frames"]} frames, {info["points_mean"]:.0f} points on average')


# ---------------------------------------------------------------------------
# Geometry

def quat_matrix(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pose_matrix(t, q):
    m = np.eye(4)
    m[:3, :3] = quat_matrix(*q)
    m[:3, 3] = t
    return m


def slerp(q0, q1, a):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dot = float(np.dot(q0, q1))
    if dot < 0:
        q1, dot = -q1, -dot
    if dot > 0.9995:
        q = q0 + a * (q1 - q0)
        return q / np.linalg.norm(q)
    theta = np.arccos(dot)
    return (np.sin((1 - a) * theta) * q0 + np.sin(a * theta) * q1) / np.sin(theta)


class Trajectory:
    """Poses (stamp in ns, translation, quaternion xyzw), interpolated."""

    def __init__(self, stamps, translations, quaternions):
        order = np.argsort(stamps)
        self.stamps = [int(stamps[i]) for i in order]
        self.t = np.asarray(translations, float)[order]
        self.q = np.asarray(quaternions, float)[order]

    def at(self, stamp, max_gap_ns=200_000_000):
        i = bisect.bisect_left(self.stamps, stamp)
        if i == 0 or i == len(self.stamps):
            if i < len(self.stamps) and self.stamps[i] == stamp:
                return pose_matrix(self.t[i], self.q[i])
            return None
        s0, s1 = self.stamps[i - 1], self.stamps[i]
        if s1 - s0 > max_gap_ns:
            return None
        a = (stamp - s0) / (s1 - s0) if s1 > s0 else 0.0
        return pose_matrix(self.t[i - 1] + a * (self.t[i] - self.t[i - 1]),
                           slerp(self.q[i - 1], self.q[i], a))


def transform(m, xyz):
    return xyz @ m[:3, :3].T + m[:3, 3]


# ---------------------------------------------------------------------------
# Bags

def open_bag(path, topics):
    import rosbag2_py
    import yaml
    with open(os.path.join(path, 'metadata.yaml')) as f:
        info = yaml.safe_load(f)['rosbag2_bagfile_information']
    storage = info.get('storage_identifier', 'sqlite3')
    if info.get('compression_format'):
        reader = rosbag2_py.SequentialCompressionReader()
    else:
        reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    missing = [t for t in topics if t not in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    return reader, types, missing


def read_messages(path, topics):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader, types, missing = open_bag(path, topics)
    classes = {name: get_message(types[name]) for name in topics if name in types}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, deserialize_message(data, classes[topic])


POINT_TYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def cloud_points(msg):
    """x, y, z, intensity (1 without the field) of a PointCloud2, float32."""
    order = '>' if msg.is_bigendian else '<'
    fields = {f.name: f for f in msg.fields if f.count == 1 and f.datatype in POINT_TYPES}
    names = [n for n in ('x', 'y', 'z', 'intensity') if n in fields]
    dtype = np.dtype({
        'names': names,
        'formats': [order + POINT_TYPES[fields[n].datatype] for n in names],
        'offsets': [fields[n].offset for n in names],
        'itemsize': msg.point_step,
    })
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = [np.frombuffer(data[r * msg.row_step:r * msg.row_step + msg.width * msg.point_step],
                          dtype=dtype) for r in range(msg.height)]
    arr = np.concatenate(rows) if rows else np.zeros(0, dtype)
    out = np.empty((len(arr), 4), np.float32)
    for k, n in enumerate(('x', 'y', 'z')):
        out[:, k] = arr[n]
    out[:, 3] = arr['intensity'] if 'intensity' in fields else 1.0
    return out[np.isfinite(out[:, :3]).all(axis=1)]


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def tf_buffer(bag):
    import rclpy.duration
    import tf2_ros
    buffer = tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=1e6))
    for topic, msg in read_messages(bag, ['/tf', '/tf_static']):
        for t in msg.transforms:
            if topic == '/tf_static':
                buffer.set_transform_static(t, 'bag')
            else:
                buffer.set_transform(t, 'bag')
    return buffer


def lookup(buffer, target, source, stamp):
    import rclpy.time
    try:
        t = buffer.lookup_transform(target, source, rclpy.time.Time(nanoseconds=stamp))
    except Exception:  # noqa: BLE001 - every tf2 error means no transform
        return None
    r, p = t.transform.rotation, t.transform.translation
    return pose_matrix([p.x, p.y, p.z], [r.x, r.y, r.z, r.w])


def convert_bag(args):
    buffer = tf_buffer(args.input)
    trajectory = None
    fixed = args.fixed
    if args.pose_topic:
        stamps, ts, qs = [], [], []
        for _, msg in read_messages(args.input, [args.pose_topic]):
            p, o = msg.pose.pose.position, msg.pose.pose.orientation
            stamps.append(stamp_ns(msg.header.stamp))
            ts.append([p.x, p.y, p.z])
            qs.append([o.x, o.y, o.z, o.w])
            fixed = msg.header.frame_id
        if not stamps:
            sys.exit(f'no messages on {args.pose_topic}')
        trajectory = Trajectory(stamps, ts, qs)
    writer = FrameWriter(args.output)
    dropped = 0
    for _, msg in read_messages(args.input, [args.cloud]):
        stamp = stamp_ns(msg.header.stamp)
        if trajectory is not None:
            base = trajectory.at(stamp)
            local = lookup(buffer, args.pose_child, msg.header.frame_id, stamp)
            m = base @ local if base is not None and local is not None else None
        else:
            m = lookup(buffer, fixed, msg.header.frame_id, stamp)
        if m is None:
            dropped += 1
            continue
        points = cloud_points(msg)
        points[:, :3] = transform(m, points[:, :3])
        writer.write(stamp, m[:3, 3], points)
    if dropped:
        print(f'dropped {dropped} clouds without a transform')
    writer.close({
        'source': os.path.abspath(args.input),
        'kind': 'bag',
        'cloud_topic': args.cloud,
        'fixed_frame': fixed,
        'poses': args.pose_topic or 'tf',
        'dropped': dropped,
    })


# ---------------------------------------------------------------------------
# Oxford Spires

def lzf_decompress(data, size):
    out = bytearray(size)
    i = o = 0
    n = len(data)
    while i < n:
        ctrl = data[i]
        i += 1
        if ctrl < 32:
            length = ctrl + 1
            out[o:o + length] = data[i:i + length]
            i += length
            o += length
        else:
            length = ctrl >> 5
            ref = o - ((ctrl & 0x1f) << 8) - 1
            if length == 7:
                length += data[i]
                i += 1
            ref -= data[i]
            i += 1
            length += 2
            for _ in range(length):
                out[o] = out[ref]
                o += 1
                ref += 1
    return bytes(out)


PCD_TYPES = {('F', 4): 'f4', ('F', 8): 'f8', ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4',
             ('I', 1): 'i1', ('I', 2): 'i2', ('I', 4): 'i4'}


def read_pcd(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline().decode('ascii', 'replace').strip()
            if not line or line.startswith('#'):
                continue
            key, _, value = line.partition(' ')
            header[key.upper()] = value.split()
            if key.upper() == 'DATA':
                break
        body = f.read()
    names = header['FIELDS']
    sizes = [int(s) for s in header['SIZE']]
    types = header['TYPE']
    counts = [int(c) for c in header.get('COUNT', ['1'] * len(names))]
    points = int(header['POINTS'][0])
    fmt = header['DATA'][0]
    # PCL pads with fields named _, which must not repeat in a dtype
    names = [n if names.count(n) == 1 else f'{n}{k}' for k, n in enumerate(names)]
    dtype = np.dtype([(n, '<' + PCD_TYPES[(t, s)], (c,)) if c > 1 else (n, '<' + PCD_TYPES[(t, s)])
                      for n, s, t, c in zip(names, sizes, types, counts)])
    if fmt == 'ascii':
        rows = np.loadtxt(body.decode().splitlines(), ndmin=2)
        arr = np.zeros(len(rows), dtype)
        col = 0
        for n, c in zip(names, counts):
            arr[n] = rows[:, col] if c == 1 else rows[:, col:col + c]
            col += c
    elif fmt == 'binary':
        arr = np.frombuffer(body[:points * dtype.itemsize], dtype)
    elif fmt == 'binary_compressed':
        compressed, size = struct.unpack('<II', body[:8])
        raw = lzf_decompress(body[8:8 + compressed], size)
        # Column after column
        arr = np.zeros(points, dtype)
        offset = 0
        for n, s, t, c in zip(names, sizes, types, counts):
            column = np.frombuffer(raw[offset:offset + points * s * c], '<' + PCD_TYPES[(t, s)])
            arr[n] = column.reshape(points, c) if c > 1 else column
            offset += points * s * c
    else:
        sys.exit(f'{path}: unknown PCD data {fmt}')
    out = np.empty((points, 4), np.float32)
    for k, n in enumerate(('x', 'y', 'z')):
        out[:, k] = arr[n]
    out[:, 3] = arr['intensity'] if 'intensity' in names else 1.0
    return out[np.isfinite(out[:, :3]).all(axis=1)], fmt


# Lidar origin in the base frame (configs/sensor.yaml: T_base_lidar).
OXFORD_LIDAR_IN_BASE = np.array([0.0, 0.0, 0.124])


def convert_oxford(args):
    stamps, ts, qs = [], [], []
    with open(os.path.join(args.input, 'gt-tum.txt')) as f:
        for line in f:
            parts = line.split()
            if len(parts) != 8 or line.startswith('#'):
                continue
            t = [float(v) for v in parts]
            stamps.append(int(round(t[0] * 1e9)))
            ts.append(t[1:4])
            qs.append(t[4:8])
    trajectory = Trajectory(stamps, ts, qs)
    pattern = re.compile(r'cloud_(\d+)_(\d+)\.pcd$')
    clouds = []
    for root, _, files in os.walk(args.input):
        for name in files:
            m = pattern.search(name)
            if m:
                clouds.append((int(m.group(1)) * 1_000_000_000 + int(m.group(2)),
                               os.path.join(root, name)))
    clouds.sort()
    writer = FrameWriter(args.output)
    dropped = 0
    data_format = None
    for stamp, path in clouds:
        m = trajectory.at(stamp)
        if m is None:
            dropped += 1
            continue
        points, data_format = read_pcd(path)
        points[:, :3] = transform(m, points[:, :3])
        writer.write(stamp, transform(m, OXFORD_LIDAR_IN_BASE[None, :])[0], points)
    print(f'{len(clouds)} clouds, {dropped} outside the ground truth trajectory')
    writer.close({
        'source': 'Oxford Spires 2024-03-12-keble-college-03, processed/vilens-slam/undist-clouds'
                  ' + processed/trajectory/gt-tum.txt',
        'kind': 'oxford',
        'fixed_frame': 'map (TLS map frame of gt-tum.txt)',
        'pcd_data': data_format,
        'dropped': dropped,
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('kind', choices=['bag', 'oxford'])
    parser.add_argument('input')
    parser.add_argument('output')
    parser.add_argument('--cloud', help='point cloud topic of a bag')
    parser.add_argument('--fixed', default='map', help='fixed frame [map]')
    parser.add_argument('--pose-topic', help='nav_msgs/Odometry with ground truth poses')
    parser.add_argument('--pose-child', default='base_footprint',
                        help='TF frame the poses are of [base_footprint]')
    args = parser.parse_args()
    if args.kind == 'bag':
        if not args.cloud:
            parser.error('bag needs --cloud')
        convert_bag(args)
    else:
        convert_oxford(args)


if __name__ == '__main__':
    main()
