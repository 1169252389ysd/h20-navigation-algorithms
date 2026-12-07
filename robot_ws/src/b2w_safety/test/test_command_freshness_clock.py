#!/usr/bin/env python3
"""A ROS clock rollback must not keep forwarding an old velocity command.

This test starts only the safety monitor in a localhost-only DDS domain. It
does not start the control bridge or publish any robot control request.
"""

import os
from pathlib import Path
import signal
import subprocess
import time

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "222"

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
         "-p", "scan_timeout_sec:=1.0"],
        env=os.environ.copy(), stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL, start_new_session=True,
    )
    rclpy.init()
    node = rclpy.create_node("command_freshness_clock_test")
    clock_pub = node.create_publisher(Clock, "/clock", 10)
    imu_pub = node.create_publisher(Imu, "/imu", 10)
    scan_pub = node.create_publisher(LaserScan, "/scan", 10)
    cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
    commands = []
    estops = []
    node.create_subscription(
        Twist, "/cmd_vel_safe",
        lambda msg: commands.append((time.monotonic(), msg.linear.x)), 10)
    node.create_subscription(
        Bool, "/emergency_stop", lambda msg: estops.append(msg.data), 10)

    def pump(seconds, clock_seconds, send_command):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            clock = Clock()
            clock.clock.sec = clock_seconds
            clock_pub.publish(clock)
            imu = Imu()
            imu.linear_acceleration.z = 9.81
            imu_pub.publish(imu)
            scan = LaserScan()
            stamp_ns = time.time_ns()
            scan.header.stamp.sec = stamp_ns // 1_000_000_000
            scan.header.stamp.nanosec = stamp_ns % 1_000_000_000
            scan.angle_increment = 0.1
            scan.ranges = [1.0]
            scan_pub.publish(scan)
            if send_command:
                cmd = Twist()
                cmd.linear.x = 0.2
                cmd_pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.03)

    try:
        pump(0.7, 10, True)
        assert any(value > 0.1 for _, value in commands), (
            "fresh command did not pass the safety monitor")
        assert not any(estops), "fresh sensors unexpectedly latched an emergency stop"

        commands.clear()
        rollback_start = time.monotonic()
        pump(0.9, 5, False)
        late_commands = [value for when, value in commands
                         if when - rollback_start > 0.65]
        assert len(late_commands) >= 2, "no late /cmd_vel_safe samples observed"
        assert all(abs(value) < 0.001 for value in late_commands), (
            f"old nonzero command survived ROS clock rollback: {late_commands[-4:]}")
        assert not any(estops), "sensor health was lost during the clock test"
        print("PASS: old velocity expires after 0.5 s despite ROS clock rollback")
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
