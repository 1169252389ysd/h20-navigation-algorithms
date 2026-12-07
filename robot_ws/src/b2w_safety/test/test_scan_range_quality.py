#!/usr/bin/env python3
"""Empty and all-invalid scans must not refresh the navigation scan gate.

Only the safety monitor runs in a localhost-only DDS domain. This test starts
no control bridge and publishes no robot control request.
"""

import math
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "226"

import rclpy
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool


def main():
    workspace = Path(__file__).resolve().parents[3]
    binary = workspace / "install/b2w_safety/lib/b2w_safety/safety_monitor"
    if not binary.is_file():
        raise RuntimeError(f"Build b2w_safety first: {binary}")
    process = subprocess.Popen(
        [str(binary), "--ros-args", "-p", "use_sim_time:=true",
         "-p", "require_scan:=true", "-p", "imu_topic:=/imu",
         "-p", "scan_pause_sec:=0.25", "-p", "scan_timeout_sec:=0.6",
         "-p", "scan_max_age_sec:=0.25", "-p", "scan_future_tolerance_sec:=0.1",
         "-p", "scan_min_valid_ranges:=1"],
        env=os.environ.copy(), stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL, start_new_session=True,
    )
    rclpy.init()
    node = rclpy.create_node("scan_range_quality_test")
    clock_pub = node.create_publisher(Clock, "/clock", 10)
    imu_pub = node.create_publisher(Imu, "/imu", 10)
    scan_pub = node.create_publisher(LaserScan, "/scan", 10)
    cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
    resume_pub = node.create_publisher(Bool, "/scan_resume", 10)
    commands = []
    estops = []
    node.create_subscription(
        Twist, "/cmd_vel_safe",
        lambda msg: commands.append((time.monotonic(), msg.linear.x)), 10)
    node.create_subscription(
        Bool, "/emergency_stop", lambda msg: estops.append(msg.data), 10)

    start = time.monotonic()

    def set_stamp(message, stamp_ns):
        message.sec = stamp_ns // 1_000_000_000
        message.nanosec = stamp_ns % 1_000_000_000

    def pump(seconds, scan_ranges, speed=0.2):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now_ns = 10_000_000_000 + int((time.monotonic() - start) * 1e9)
            clock = Clock()
            set_stamp(clock.clock, now_ns)
            clock_pub.publish(clock)
            imu = Imu()
            imu.linear_acceleration.z = 9.81
            imu_pub.publish(imu)
            scan = LaserScan()
            set_stamp(scan.header.stamp, now_ns)
            scan.range_min = 0.1
            scan.range_max = 30.0
            scan.angle_increment = 0.1
            scan.ranges = scan_ranges
            scan_pub.publish(scan)
            cmd = Twist()
            cmd.linear.x = speed
            cmd_pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.03)

    try:
        pump(0.45, [1.0, math.inf])
        assert any(value > 0.1 for _, value in commands), "valid scan did not pass"
        assert not any(estops), "valid scan latched estop"

        commands.clear()
        gap_start = time.monotonic()
        pump(0.34, [math.inf, math.nan, 31.0])
        paused = [value for when, value in commands if when - gap_start > 0.27]
        assert paused and all(abs(value) < 0.001 for value in paused), (
            f"invalid scans refreshed watchdog: {paused}")
        assert not any(estops), "short invalid-scan period latched estop"

        commands.clear()
        pump(0.35, [1.0, math.inf])
        assert commands and all(abs(value) < 0.001 for _, value in commands), "recovered scans replayed old motion"
        pump(0.12, [1.0, math.inf], speed=0.0)
        resume_pub.publish(Bool(data=True))
        pump(0.1, [1.0, math.inf], speed=0.0)
        commands.clear()
        pump(0.25, [1.0, math.inf])
        assert any(value > 0.1 for _, value in commands), (
            "valid scans did not resume after invalid scans")
        assert not any(estops), "valid-scan recovery latched estop"

        commands.clear()
        pump(0.75, [])
        assert any(estops), "continued empty scans did not latch estop"
        assert commands and abs(commands[-1][1]) < 0.001, (
            "empty scans did not stop output")

        commands.clear()
        pump(0.2, [1.0])
        assert commands and all(abs(value) < 0.001 for _, value in commands), (
            "valid scans automatically cleared hard estop")
        print("PASS: invalid scans pause then hard-stop; valid scan needs neutral approval; hard latch never resumes")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=3)


if __name__ == "__main__":
    main()
