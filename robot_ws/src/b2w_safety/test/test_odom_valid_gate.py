#!/usr/bin/env python3
"""Local-only ROS test for the latched odometry-validity motion gate.

Only the safety monitor is started, in a private localhost DDS domain. The
control bridge and robot request publisher are never started.
"""

import os
from pathlib import Path
import signal
import subprocess
import time

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "229"

import rclpy
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


def run_case(case, binary):
    process = subprocess.Popen(
        [str(binary), "--ros-args", "-p", "use_sim_time:=true",
         "-p", "imu_topic:=/imu", "-p", "require_odom_valid:=true",
         "-p", "odom_valid_timeout_sec:=0.30"],
        env=os.environ.copy(), stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL, start_new_session=True,
    )
    rclpy.init()
    node = rclpy.create_node(f"odom_valid_{case}_test")
    clock_pub = node.create_publisher(Clock, "/clock", 10)
    imu_pub = node.create_publisher(Imu, "/imu", 10)
    valid_pub = node.create_publisher(Bool, "/b2w_nav/odom_valid", 10)
    cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
    commands = []
    estops = []
    node.create_subscription(
        Twist, "/cmd_vel_safe",
        lambda msg: commands.append((time.monotonic(), msg.linear.x)), 10)
    node.create_subscription(
        Bool, "/emergency_stop", lambda msg: estops.append(msg.data), 10)
    start = time.monotonic()

    def pump(seconds, valid, *, clock_origin_ns=10_000_000_000, with_cmd=True):
        begin = time.monotonic()
        end = begin + seconds
        while time.monotonic() < end:
            clock = Clock()
            stamp = clock_origin_ns + int((time.monotonic() - start) * 1e9)
            clock.clock.sec = stamp // 1_000_000_000
            clock.clock.nanosec = stamp % 1_000_000_000
            clock_pub.publish(clock)
            imu = Imu()
            imu.linear_acceleration.z = 9.81
            imu_pub.publish(imu)
            if valid is not None:
                valid_pub.publish(Bool(data=valid))
            if with_cmd:
                cmd = Twist()
                cmd.linear.x = 0.2
                cmd_pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.03)
        return begin

    def require_zero_since(when, label):
        recent = [value for t, value in commands if t >= when + 0.12]
        assert recent and all(abs(value) < 0.001 for value in recent), (
            f"{case}/{label}: unsafe output {recent}")

    try:
        begin = pump(0.45, None)
        require_zero_since(begin, "startup without validity")
        begin = pump(0.20, False)
        require_zero_since(begin, "startup with explicit false")
        assert not estops, f"{case}: startup invalidity latched estop"

        commands.clear()
        begin = pump(0.20, True, with_cmd=False)
        require_zero_since(begin, "first true without a fresh command")
        commands.clear()
        pump(0.42, True)
        assert any(value > 0.1 for _, value in commands), (
            f"{case}: fresh valid heartbeat and command did not pass")

        commands.clear()
        if case == "false":
            begin = pump(0.25, False)
        elif case == "stale":
            begin = pump(0.58, None)
        elif case == "clock_rollback":
            begin = pump(0.30, True, clock_origin_ns=5_000_000_000)
        else:
            raise ValueError(case)

        assert any(estops), f"{case}: fault did not latch emergency stop"
        if case == "stale":
            recent = [value for t, value in commands if t >= begin + 0.40]
            assert recent and all(abs(value) < 0.001 for value in recent), (
                f"{case}: unsafe output after timeout {recent}")
        else:
            require_zero_since(begin, "fault")

        commands.clear()
        begin = pump(0.22, True, clock_origin_ns=(
            5_000_000_000 if case == "clock_rollback" else 10_000_000_000))
        require_zero_since(begin, "must not auto-recover after latch")
        print(f"PASS: {case} latches zero and requires restart")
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
    for case in ("false", "stale", "clock_rollback"):
        run_case(case, binary)


if __name__ == "__main__":
    main()
