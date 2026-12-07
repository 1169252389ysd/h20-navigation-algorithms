#!/usr/bin/env python3
"""ROS clock rollback must not disable IMU loss or collision detection.

Only the safety monitor runs in a localhost-only DDS domain. No control bridge
or robot request publisher is started.
"""

import os
from pathlib import Path
import signal
import subprocess
import time

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "223"

import rclpy
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


def run_case(case, binary):
    process = subprocess.Popen(
        [str(binary), "--ros-args", "-p", "use_sim_time:=true",
         "-p", "require_scan:=false", "-p", "imu_topic:=/imu",
         "-p", "collision_duration_ms:=100"],
        env=os.environ.copy(), stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL, start_new_session=True,
    )
    rclpy.init()
    node = rclpy.create_node(f"safety_clock_{case}_test")
    clock_pub = node.create_publisher(Clock, "/clock", 10)
    imu_pub = node.create_publisher(Imu, "/imu", 10)
    cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
    commands = []
    estops = []
    node.create_subscription(
        Twist, "/cmd_vel_safe", lambda msg: commands.append(msg.linear.x), 10)
    node.create_subscription(
        Bool, "/emergency_stop", lambda msg: estops.append(msg.data), 10)

    def pump(seconds, clock_seconds, imu_accel_g):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            clock = Clock()
            clock.clock.sec = clock_seconds
            clock_pub.publish(clock)
            if imu_accel_g is not None:
                imu = Imu()
                imu.linear_acceleration.z = 9.81 * imu_accel_g
                imu_pub.publish(imu)
            cmd = Twist()
            cmd.linear.x = 0.2
            cmd_pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.03)

    try:
        pump(0.7, 10, 1.0)
        assert any(value > 0.1 for value in commands), (
            f"{case}: fresh command did not pass")
        assert not any(estops), f"{case}: healthy startup latched estop"
        commands.clear()
        if case == "imu_loss":
            pump(1.3, 5, None)
        elif case == "collision":
            pump(0.05, 10, 4.0)
            assert not any(estops), "collision latched before sustained acceleration"
            pump(0.4, 5, 4.0)
        else:
            raise ValueError(case)
        assert any(estops), f"{case}: no estop after ROS clock rollback"
        assert commands and abs(commands[-1]) < 0.001, (
            f"{case}: nonzero velocity survived fault")
        print(f"PASS: {case} latches zero after ROS clock rollback")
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


def main():
    workspace = Path(__file__).resolve().parents[3]
    binary = workspace / "install/b2w_safety/lib/b2w_safety/safety_monitor"
    if not binary.is_file():
        raise RuntimeError(f"Build b2w_safety first: {binary}")
    cases = [os.environ["B2W_SAFETY_TEST_CASE"]] if "B2W_SAFETY_TEST_CASE" in os.environ else [
        "imu_loss", "collision"]
    for case in cases:
        run_case(case, binary)


if __name__ == "__main__":
    main()
