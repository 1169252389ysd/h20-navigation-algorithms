#!/usr/bin/env python3
"""Guarded sport odometry TF candidate. Private topic by default.

The source /sport_odom is stamped on H20 arrival. This node never adjusts
that clock. Public /tf requires an explicit opt-in after a single-owner check.
"""

import math
import os

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

from nav_time_rebase_math import ContinuousOdom, PlanarPose, NSEC, quaternion_yaw


class SportOdomToTf(Node):
    def __init__(self):
        super().__init__("sport_odom_to_tf")
        public = bool(self.declare_parameter("allow_public_tf", False).value)
        if public and os.environ.get("ROS_DOMAIN_ID", "0") == "0":
            self.get_logger().warn("publishing public odom->base_link TF on domain 0")
        topic = "/tf" if public else "/b2w_sport_candidate/tf"
        self.tf_pub = self.create_publisher(TFMessage, topic, 100)
        self.create_subscription(Odometry, "/sport_odom", self.on_odom,
                                 qos_profile_sensor_data)
        self.continuity = ContinuousOdom(max_gap_ns=100_000_000)
        self.last_pub_ns = None
        self.accepted = 0
        self.dropped = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info(f"sport TF output: {topic}")

    def on_odom(self, msg):
        stamp_ns = msg.header.stamp.sec * NSEC + msg.header.stamp.nanosec
        age_ns = self.get_clock().now().nanoseconds - stamp_ns
        if (msg.header.frame_id != "odom" or msg.child_frame_id != "base_link" or
                not -50_000_000 <= age_ns <= 250_000_000):
            self.dropped += 1
            return
        pose = msg.pose.pose
        try:
            yaw = quaternion_yaw(pose.orientation.x, pose.orientation.y,
                                 pose.orientation.z, pose.orientation.w)
        except ValueError:
            self.dropped += 1
            return
        filtered, _ = self.continuity.step(PlanarPose(
            stamp_ns, pose.position.x, pose.position.y, yaw))
        if filtered is None:
            self.dropped += 1
            return
        if self.last_pub_ns is not None and stamp_ns - self.last_pub_ns < 20_000_000:
            return
        self.last_pub_ns = stamp_ns
        tf = TransformStamped()
        tf.header = msg.header
        tf.child_frame_id = "base_link"
        tf.transform.translation.x = filtered.x
        tf.transform.translation.y = filtered.y
        tf.transform.translation.z = 0.0
        tf.transform.rotation.z = math.sin(filtered.yaw / 2.0)
        tf.transform.rotation.w = math.cos(filtered.yaw / 2.0)
        self.tf_pub.publish(TFMessage(transforms=[tf]))
        self.accepted += 1

    def report(self):
        self.get_logger().info(
            f"sport TF accepted={self.accepted} dropped={self.dropped} "
            f"jump_rejected={self.continuity.rejected_jumps}")


def main():
    rclpy.init()
    node = SportOdomToTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
