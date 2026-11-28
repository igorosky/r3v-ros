#!/usr/bin/env python3
"""Records what reaches a subscriber during the system runs (S1-S3).

Messages are taken serialized and only their headers are read, so the probe
adds little load. Every message becomes a row of messages.csv: topic, wall
clock time it arrived, header stamp, serialized size and, for the voxel
stream, kind and sequence. Optionally images go into a lossless FFV1 video
(S2), and processes matching --proc are sampled (CPU ticks, RSS) every 0.5 s.

  probe.py --out DIR [--cloud TOPIC] [--image TOPIC] [--voxels TOPIC ...]
           [--video PATH --video-fps 15 --video-max-frames N] [--proc NAME ...]
"""

import argparse
import os
import signal
import struct
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)


def align(offset, n):
    # CDR aligns relative to the end of the 4 byte encapsulation header
    return 4 + (offset - 4 + n - 1) // n * n


def read_header(raw):
    """stamp (ns) and the offset after std_msgs/Header."""
    sec, nanosec = struct.unpack_from('<iI', raw, 4)
    length, = struct.unpack_from('<I', raw, 12)
    return sec * 1_000_000_000 + nanosec, 16 + length


def voxel_fields(raw, offset):
    """kind, sequence and payload size of r3v_interfaces/VoxelMapUpdate."""
    offset = align(offset, 8)
    _session, sequence = struct.unpack_from('<QQ', raw, offset)
    offset += 16
    kind, compression = struct.unpack_from('<BB', raw, offset)
    offset = align(offset + 2, 8) + 8  # resolution
    offset = align(offset, 4)
    size, = struct.unpack_from('<I', raw, offset)
    return kind, compression, sequence, size


def image_fields(raw, offset):
    """height, width, encoding and pixels of sensor_msgs/Image."""
    offset = align(offset, 4)
    height, width, length = struct.unpack_from('<III', raw, offset)
    offset += 12
    encoding = raw[offset:offset + length - 1].decode()
    offset += length + 1  # is_bigendian
    offset = align(offset, 4)
    _step, size = struct.unpack_from('<II', raw, offset)
    offset += 8
    return height, width, encoding, raw[offset:offset + size]


class Probe(Node):
    def __init__(self, args):
        super().__init__('r3v_probe')
        os.makedirs(args.out, exist_ok=True)
        self.lock = threading.Lock()
        self.messages = open(os.path.join(args.out, 'messages.csv'), 'w')
        self.messages.write('topic,recv_ns,stamp_ns,bytes,kind,compression,sequence,payload\n')
        self.video = None
        self.video_frames = 0
        self.args = args
        from sensor_msgs.msg import Image, PointCloud2
        from r3v_interfaces.msg import VoxelMapUpdate
        self.subs = []
        if args.cloud:
            self.subs.append(self.create_subscription(
                PointCloud2, args.cloud, lambda m, t=args.cloud: self.on_plain(t, m),
                qos_profile_sensor_data, raw=True))
        if args.image:
            self.subs.append(self.create_subscription(
                Image, args.image, self.on_image, qos_profile_sensor_data, raw=True))
        reliable = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                              reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        for topic in args.voxels:
            self.subs.append(self.create_subscription(
                VoxelMapUpdate, topic, lambda m, t=topic: self.on_voxels(t, m), reliable,
                raw=True))

    def row(self, *fields):
        with self.lock:
            self.messages.write(','.join(str(f) for f in fields) + '\n')

    def on_plain(self, topic, raw):
        recv = time.time_ns()
        stamp, _ = read_header(raw)
        self.row(topic, recv, stamp, len(raw), '', '', '', '')

    def on_voxels(self, topic, raw):
        recv = time.time_ns()
        stamp, offset = read_header(raw)
        kind, compression, sequence, size = voxel_fields(raw, offset)
        self.row(topic, recv, stamp, len(raw), kind, compression, sequence, size)

    def on_image(self, raw):
        recv = time.time_ns()
        stamp, offset = read_header(raw)
        self.row(self.args.image, recv, stamp, len(raw), '', '', '', '')
        if not self.args.video or self.video_frames >= self.args.video_max_frames:
            return
        height, width, encoding, pixels = image_fields(raw, offset)
        formats = {'bgra8': 'bgra', 'rgba8': 'rgba', 'bgr8': 'bgr24', 'rgb8': 'rgb24'}
        if self.video is None:
            self.video = subprocess.Popen(
                ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo',
                 '-pix_fmt', formats[encoding], '-s', f'{width}x{height}',
                 '-r', str(self.args.video_fps), '-i', '-', '-c:v', 'ffv1', '-level', '3',
                 '-pix_fmt', 'yuv420p', self.args.video],
                stdin=subprocess.PIPE)
        self.video.stdin.write(pixels)
        self.video_frames += 1

    def close(self):
        with self.lock:
            self.messages.close()
        if self.video is not None:
            self.video.stdin.close()
            self.video.wait()


def sample_processes(out, names, stop):
    """CPU ticks and RSS of the processes whose command line has one of
    `names`, plus the whole machine, every 0.5 s."""
    with open(os.path.join(out, 'processes.csv'), 'w') as f:
        f.write('t_ns,pid,name,utime,stime,rss_kb,cpu_total_ticks,cpu_idle_ticks\n')
        while not stop.is_set():
            now = time.time_ns()
            with open('/proc/stat') as stat:
                cpu = [int(v) for v in stat.readline().split()[1:]]
            total, idle = sum(cpu), cpu[3] + cpu[4]
            for pid in filter(str.isdigit, os.listdir('/proc')):
                try:
                    with open(f'/proc/{pid}/cmdline', 'rb') as c:
                        cmdline = c.read().replace(b'\0', b' ').decode(errors='replace')
                    name = next((n for n in names if n in cmdline), None)
                    if name is None or 'probe.py' in cmdline:
                        continue
                    with open(f'/proc/{pid}/stat') as s:
                        fields = s.read().rsplit(')', 1)[1].split()
                    with open(f'/proc/{pid}/status') as s:
                        rss = next((line.split()[1] for line in s if line.startswith('VmRSS')), 0)
                    f.write(f'{now},{pid},{name},{fields[11]},{fields[12]},{rss},{total},{idle}\n')
                except (FileNotFoundError, ProcessLookupError, IndexError):
                    continue
            f.flush()
            stop.wait(0.5)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', required=True)
    parser.add_argument('--cloud')
    parser.add_argument('--image')
    parser.add_argument('--voxels', action='append', default=[])
    parser.add_argument('--video')
    parser.add_argument('--video-fps', type=float, default=15.0)
    parser.add_argument('--video-max-frames', type=int, default=900)
    parser.add_argument('--proc', action='append', default=[])
    args = parser.parse_args()

    rclpy.init()
    probe = Probe(args)
    stop = threading.Event()
    sampler = None
    if args.proc:
        sampler = threading.Thread(target=sample_processes, args=(args.out, args.proc, stop),
                                   daemon=True)
        sampler.start()

    def shutdown(*_):
        stop.set()

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    while not stop.is_set():
        rclpy.spin_once(probe, timeout_sec=0.1)
    probe.close()
    if sampler:
        sampler.join(timeout=2)
    probe.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
