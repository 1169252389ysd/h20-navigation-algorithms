#!/usr/bin/env python3
"""L2 ROS smoke test for 10 Hz TF consumed by a 20 Hz validity publisher.

Uses only localhost DDS in a private domain. It starts no Nav2, control bridge,
or robot topic.
"""

import os
from pathlib import Path
import signal
import subprocess
import sys
import time

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "230"

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster


def main():
    script = Path(__file__).resolve().parents[1] / "scripts/tf_body_odom_publisher.py"
    process = subprocess.Popen(
        [sys.executable, str(script)], env=os.environ.copy(),
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    rclpy.init()
    node = rclpy.create_node("tf_body_odom_10hz_heartbeat_test")
    broadcaster = TransformBroadcaster(node)
    health = []
    odom = []
    node.create_subscription(Bool, "/b2w_nav/odom_valid",
                             lambda msg: health.append(msg.data), 10)
    node.create_subscription(Odometry, "/b2w_nav/odom",
                             lambda msg: odom.append(msg), 10)

    try:
        started = time.monotonic()
        next_tf = started
        while time.monotonic() - started < 2.5:
            now = time.monotonic()
            if now >= next_tf:
                tf = TransformStamped()
                tf.header.stamp = node.get_clock().now().to_msg()
                tf.header.frame_id = "odom"
                tf.child_frame_id = "base_link"
                tf.transform.translation.x = 0.1 * (now - started)
                tf.transform.rotation.w = 1.0
                broadcaster.sendTransform(tf)
                next_tf += 0.1
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.005)

        assert process.poll() is None, "odometry publisher exited"
        assert len(odom) >= 10, f"too few valid odometry samples: {len(odom)}"
        assert True in health, "never acquired a valid TF heartbeat"
        first_true = health.index(True)
        tail = health[first_true:]
        assert len(tail) >= 12, f"too few post-warmup health samples: {len(tail)}"
        assert all(tail), f"fresh 10 Hz TF falsely failed a 20 Hz health poll: {tail}"

        # Once TF stops, the latest transform must lose validity before the
        # safety monitor's own heartbeat timeout would become the only guard.
        while time.monotonic() - started < 2.95:
            rclpy.spin_once(node, timeout_sec=0.02)
        assert health[-1] is False, "stale TF kept a valid heartbeat"
        print("PASS: 10 Hz TF stays valid at 20 Hz polls, then goes false when stale")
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
