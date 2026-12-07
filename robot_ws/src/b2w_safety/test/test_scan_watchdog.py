#!/usr/bin/env python3
"""Isolated-domain smoke test for the navigation scan safety gate.

Run after building b2w_safety, with ROS 2 Humble sourced. This test never
starts the control bridge and uses localhost-only DDS in a private domain.
"""

import os
from pathlib import Path
import signal
import subprocess
import time

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "221"

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool


def main():
    workspace = Path(__file__).resolve().parents[3]
    binary = workspace / "install/b2w_safety/lib/b2w_safety/safety_monitor"
    if not binary.is_file():
        raise RuntimeError(f"Build b2w_safety first: {binary}")
    process = subprocess.Popen(
        [str(binary), "--ros-args", "-p", "require_scan:=true",
         "-p", "imu_topic:=/imu", "-p", "scan_timeout_sec:=0.4"],
        env=os.environ.copy(), stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE, start_new_session=True,
    )
    rclpy.init()
    node = rclpy.create_node("scan_watchdog_test")
    imu_pub = node.create_publisher(Imu, "/imu", 10)
    scan_pub = node.create_publisher(LaserScan, "/scan", 10)
    cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
    commands = []
    estops = []
    node.create_subscription(Twist, "/cmd_vel_safe", lambda msg: commands.append(msg.linear.x), 10)
    node.create_subscription(Bool, "/emergency_stop", lambda msg: estops.append(msg.data), 10)

    def drive(seconds, with_scan, fixed_scan_stamp=None):
        end = time.monotonic() + seconds
        last_scan_stamp = None
        while time.monotonic() < end:
            imu = Imu()
            imu.linear_acceleration.z = 9.81
            imu_pub.publish(imu)
            if with_scan:
                scan = LaserScan()
                scan.header.stamp = fixed_scan_stamp or node.get_clock().now().to_msg()
                last_scan_stamp = scan.header.stamp
                scan.angle_increment = 0.1
                scan.ranges = [1.0]
                scan_pub.publish(scan)
            cmd = Twist()
            cmd.linear.x = 0.2
            cmd_pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.03)
        return last_scan_stamp

    try:
        drive(0.6, False)
        assert commands and all(abs(value) < 0.001 for value in commands), (
            "motion passed before first scan")
        assert not any(estops), "startup without scan latched estop"

        commands.clear()
        last_scan_stamp = drive(0.4, True)
        assert any(value > 0.1 for value in commands), "fresh scan did not release motion"

        commands.clear()
        drive(0.7, True, fixed_scan_stamp=last_scan_stamp)
        assert any(estops), "repeated stale scan header did not latch estop"
        assert commands and abs(commands[-1]) < 0.001, "stale scan did not stop motion"

        commands.clear()
        drive(0.3, True)
        assert commands and all(abs(value) < 0.001 for value in commands), (
            "motion resumed without manual reset")
        print("PASS: no scan blocks motion; fresh scan passes; duplicate headers time out and latch zero")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=3)


if __name__ == "__main__":
    main()
