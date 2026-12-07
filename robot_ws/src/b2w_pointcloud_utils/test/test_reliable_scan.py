#!/usr/bin/env python3
"""Isolated ROS integration test for the Reliable cloud-to-scan adapter.

Run after building b2w_pointcloud_utils, with ROS_LOCALHOST_ONLY=1 and an
otherwise unused ROS_DOMAIN_ID. No robot topics or motion are involved.
"""

import math
import os
import signal
import statistics
import subprocess
import threading
import time
import unittest
from pathlib import Path

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


PACKAGE = Path(__file__).resolve().parents[1]


class ReliableScanIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        domain = os.environ.get('ROS_DOMAIN_ID', '')
        if (os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
                not domain.isdigit() or not 200 <= int(domain) <= 232):
            raise RuntimeError(
                'Refusing to publish test TF/clouds without '
                'ROS_LOCALHOST_ONLY=1 and a dedicated ROS_DOMAIN_ID 200..232')

    def setUp(self):
        self.processes = []
        rclpy.init()
        self.node = rclpy.create_node('reliable_scan_integration_test')
        self.received = {}
        self.arrival = {}
        self.sent = {}
        self.age_ms = {}
        self.sub = self.node.create_subscription(
            LaserScan, '/test_scan', self._on_scan,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pub = self.node.create_publisher(
            PointCloud2, '/test_points',
            QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))

    def tearDown(self):
        for process in reversed(self.processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in reversed(self.processes):
            try:
                process.communicate(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.communicate(timeout=4)
        self.node.destroy_node()
        rclpy.shutdown()

    def _on_scan(self, scan):
        stamp = (scan.header.stamp.sec, scan.header.stamp.nanosec)
        self.received[stamp] = scan
        self.arrival[stamp] = time.monotonic()
        header_ns = scan.header.stamp.sec * 1000000000 + scan.header.stamp.nanosec
        self.age_ms[stamp] = (
            self.node.get_clock().now().nanoseconds - header_ns) / 1000000.0

    def _start(self, command):
        process = subprocess.Popen(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, env=os.environ.copy(), start_new_session=True)
        self.processes.append(process)
        return process

    def _spin_until(self, predicate, seconds=8.0):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return True
            for process in self.processes:
                if process.poll() is not None:
                    raise AssertionError(
                        f'process exited early: {process.args}; '
                        f'output={process.communicate()[0]}')
        return False

    def _send_cloud(self, frame_id='rslidar', points=None):
        header = Header()
        header.stamp = self.node.get_clock().now().to_msg()
        header.frame_id = frame_id
        if points is None:
            points = [
            (0.3, 0.0, 0.0),  # below the chosen 0.5 m scan cutoff
            (1.0, 0.0, 0.0),  # nearest forward hit in rslidar
            (3.0, 0.0, 0.0),  # farther point in the same angular bin
            (1.0, 1.0, 0.0),  # diagonal inside trusted front sector
            (-2.0, 0.0, 0.0), # blocked rear hit; no rear scan bin exists
            (0.1, 0.0, 2.0),  # filtered by max_height in rslidar
            ]
        cloud = point_cloud2.create_cloud_xyz32(header, points)
        stamp = (header.stamp.sec, header.stamp.nanosec)
        self.sent[stamp] = time.monotonic()
        self.pub.publish(cloud)
        return stamp

    def test_reliable_qos_front_sector_and_filters(self):
        self._start([
            'ros2', 'run', 'tf2_ros', 'static_transform_publisher',
            '--x', '1', '--y', '0', '--z', '0.331',
            '--frame-id', 'base_link', '--child-frame-id', 'rslidar',
        ])
        self._start([
            'ros2', 'run', 'b2w_pointcloud_utils',
            'reliable_pointcloud_to_laserscan', '--ros-args',
            '--params-file', str(PACKAGE / 'config' / 'pointcloud_to_laserscan.yaml'),
            '-r', 'cloud_in:=/test_points', '-r', 'scan:=/test_scan',
        ])
        self.assertTrue(self._spin_until(
            lambda: len(self.node.get_subscriptions_info_by_topic('/test_points')) > 0),
            'scanner never subscribed to cloud')
        cloud_readers = self.node.get_subscriptions_info_by_topic('/test_points')
        self.assertEqual(1, len(cloud_readers))
        self.assertEqual(
            ReliabilityPolicy.RELIABLE, cloud_readers[0].qos_profile.reliability)

        # Warm up until TF has reached the scanner's own listener.
        warmup_deadline = time.monotonic() + 6.0
        while not self.received and time.monotonic() < warmup_deadline:
            self._send_cloud()
            self._spin_until(lambda: bool(self.received), seconds=0.2)
        self.assertTrue(self.received, 'no front-sector scan was published')
        self.received.clear()

        expected = []
        for _ in range(12):
            expected.append(self._send_cloud())
            rclpy.spin_once(self.node, timeout_sec=0.025)
            time.sleep(0.025)
        self.assertTrue(self._spin_until(
            lambda: set(expected).issubset(self.received), seconds=6.0),
            f'missing scan frames: {set(expected) - set(self.received)}')

        scan = self.received[expected[0]]
        self.assertEqual('rslidar', scan.header.frame_id)
        self.assertAlmostEqual(-math.pi / 2, scan.angle_min, places=5)
        self.assertAlmostEqual(math.pi / 2, scan.angle_max, places=5)
        self.assertAlmostEqual(0.1, scan.scan_time)
        self.assertAlmostEqual(0.5, scan.range_min)
        self.assertAlmostEqual(30.0, scan.range_max)
        zero_index = int((0.0 - scan.angle_min) / scan.angle_increment)
        diagonal_index = int((math.pi / 4 - scan.angle_min) / scan.angle_increment)
        self.assertAlmostEqual(1.0, scan.ranges[zero_index], places=3)
        self.assertAlmostEqual(math.sqrt(2), scan.ranges[diagonal_index], places=3)
        self.assertEqual(2, sum(math.isfinite(value) for value in scan.ranges))

        # The real repacked cloud has roughly 32k points at 10 Hz. This is a
        # bounded local load check, not a substitute for H20 frame matching.
        large_points = [
            (1.0, 0.0, 0.0), (3.0, 0.0, 0.0), (1.0, 1.0, 0.0),
        ] + [(0.1, 0.0, 2.0)] * 31997
        load_expected = []
        load_done = threading.Event()

        def publish_load():
            for _ in range(30):
                load_expected.append(self._send_cloud(points=large_points))
                time.sleep(0.1)
            load_done.set()

        producer = threading.Thread(target=publish_load)
        producer.start()
        completed = self._spin_until(
            lambda: load_done.is_set() and
            set(load_expected).issubset(self.received), seconds=8.0)
        producer.join(timeout=1.0)
        self.assertTrue(completed,
            f'32k-point scan frames missing: {set(load_expected) - set(self.received)}')
        latencies_ms = [
            (self.arrival[stamp] - self.sent[stamp]) * 1000.0
            for stamp in load_expected
        ]
        finite_bins = [
            sum(math.isfinite(value) for value in self.received[stamp].ranges)
            for stamp in load_expected
        ]
        self.assertGreaterEqual(min(finite_bins), 2)
        ages_ms = [self.age_ms[stamp] for stamp in load_expected]
        print(
            f'large_cloud_scan_match={len(load_expected)}/{len(load_expected)} '
            f'finite_bins_min={min(finite_bins)} '
            f'latency_median_ms={statistics.median(latencies_ms):.2f} '
            f'latency_max_ms={max(latencies_ms):.2f} '
            f'header_age_median_ms={statistics.median(ages_ms):.2f} '
            f'header_age_max_ms={max(ages_ms):.2f}')

        # A cloud whose frame has no TF must not be mislabeled as base_link.
        missing_tf_stamp = self._send_cloud(frame_id='unknown_frame')
        self._spin_until(lambda: False, seconds=0.3)
        self.assertNotIn(missing_tf_stamp, self.received)

        malformed = PointCloud2()
        malformed.header.stamp = self.node.get_clock().now().to_msg()
        malformed.header.frame_id = 'rslidar'
        malformed.height = 1
        malformed.width = 1
        self.pub.publish(malformed)
        self._spin_until(lambda: False, seconds=0.3)
        self.assertTrue(all(process.poll() is None for process in self.processes))
        recovery_stamp = self._send_cloud()
        self.assertTrue(self._spin_until(
            lambda: recovery_stamp in self.received, seconds=2.0),
            'scanner did not recover after malformed cloud')


if __name__ == '__main__':
    unittest.main()
