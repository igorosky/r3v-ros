#!/usr/bin/env python3
"""Drives the simulated rover along a fixed route and records it (record_sim.sh
runs it in the r3v-experiments image, on the simulation's ROS domain).

Waits until the self-filtered Fast-LIO cloud flows, starts `ros2 bag record`,
enables the drive and sends /cmd_vel (scaled -1..1, as the operator's joystick)
segment by segment, then stops the rover and the recording.
"""

import argparse
import json
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool

CLOUD = '/fast_lio/cloud_registered_body_filtered'
TOPICS = [CLOUD, '/fast_lio/cloud_registered_body', '/fast_lio/odometry', '/tf', '/tf_static',
          '/robot_description', '/joint_states', '/sim/ground_truth/odom', '/clock']

# (seconds, linear, angular): straight runs and arcs, a loop back near the start
ROUTE = [
    (4, 0.0, 0.0),
    (20, 1.0, 0.0),
    (14, 0.8, 0.6),
    (16, 1.0, 0.0),
    (14, 0.8, 0.6),
    (20, 1.0, 0.0),
    (14, 0.8, 0.6),
    (16, 1.0, 0.0),
    (14, 0.8, 0.6),
    (10, 1.0, -0.4),
    (6, 0.0, 0.0),
]


class Driver(Node):
    def __init__(self, enable_topic):
        super().__init__('r3v_sim_driver')
        self.clouds = 0
        self.create_subscription(PointCloud2, CLOUD, self.on_cloud, qos_profile_sensor_data)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 1)
        self.enable = self.create_publisher(Bool, enable_topic, 1)

    def on_cloud(self, _):
        self.clouds += 1

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def drive(self, linear, angular, seconds):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        end = time.time() + seconds
        while time.time() < end:
            self.cmd.publish(msg)
            self.enable.publish(Bool(data=True))
            self.spin_for(0.05)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, help='bag directory to create')
    parser.add_argument('--enable-topic', default='/drive_driver/set_control_enabled')
    parser.add_argument('--wait', type=float, default=180, help='longest wait for Fast-LIO [s]')
    args = parser.parse_args()

    rclpy.init()
    node = Driver(args.enable_topic)
    start = time.time()
    while node.clouds < 20:
        if time.time() - start > args.wait:
            raise SystemExit(f'no {CLOUD} after {args.wait} s')
        node.spin_for(0.5)
    print(f'{CLOUD} flows after {time.time() - start:.0f} s, recording', flush=True)
    # MCAP with zstd chunks: read in place, unlike rosbag2's file compression
    recorder = subprocess.Popen(['ros2', 'bag', 'record', '-o', args.out, '-s', 'mcap',
                                 '--storage-preset-profile', 'zstd_fast', *TOPICS],
                                start_new_session=True)
    node.spin_for(3)
    for seconds, linear, angular in ROUTE:
        print(f'cmd_vel {linear} {angular} for {seconds} s', flush=True)
        node.drive(linear, angular, seconds)
    node.drive(0, 0, 2)
    os.killpg(recorder.pid, signal.SIGINT)
    recorder.wait(timeout=60)
    with open(os.path.join(args.out, 'r3v-experiment.json'), 'w') as f:
        json.dump({'cloud_topic': CLOUD, 'fixed_frame': 'map',
                   'ground_truth_topic': '/sim/ground_truth/odom',
                   'ground_truth_child': 'base_footprint', 'source': 'gazebo'}, f, indent=2)
    print(f'recorded {args.out}', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
