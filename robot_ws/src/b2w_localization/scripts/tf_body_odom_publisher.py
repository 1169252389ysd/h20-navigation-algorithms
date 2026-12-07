#!/usr/bin/env python3
"""Candidate Nav2 odometry from the single public odom->base_link TF.

Publishes no Odometry sample on invalid/stale TF. Consumers must also gate
motion on /b2w_nav/odom_valid (including timeout if this process dies);
Nav2 alone can retain an earlier twist and is not a stop mechanism.
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from tf_body_odom_math import BodyTwistEstimator, Pose2D, validity_heartbeat


def quaternion_yaw(quaternion):
    values = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("non-finite TF quaternion")
    norm_squared = sum(value * value for value in values)
    if not 0.9 <= norm_squared <= 1.1:
        raise ValueError("unnormalized TF quaternion")
    x, y, z, w = (value / math.sqrt(norm_squared) for value in values)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class TfBodyOdomPublisher(Node):
    def __init__(self):
        super().__init__("tf_body_odom_publisher")
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        odom_topic = self.declare_parameter("odom_topic", "/b2w_nav/odom").value
        valid_topic = self.declare_parameter("valid_topic", "/b2w_nav/odom_valid").value
        frequency = float(self.declare_parameter("frequency_hz", 20.0).value)
        if not self.odom_frame or not self.base_frame or frequency <= 0 or not math.isfinite(frequency):
            raise ValueError("invalid TF frame or sample rate")

        self.estimator = BodyTwistEstimator(
            max_age_sec=float(self.declare_parameter("max_tf_age_sec", 0.25).value),
            future_tolerance_sec=float(
                self.declare_parameter("future_tolerance_sec", 0.05).value
            ),
            max_gap_sec=float(self.declare_parameter("max_sample_gap_sec", 0.30).value),
            max_linear_speed=float(self.declare_parameter("max_linear_speed", 1.5).value),
            max_angular_speed=float(self.declare_parameter("max_angular_speed", 1.2).value),
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self.valid_pub = self.create_publisher(Bool, valid_topic, 10)
        self.last_reason = None
        self.last_valid_tf_stamp = None
        self.timer = self.create_timer(1.0 / frequency, self.tick)

    def tick(self):
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        transform = None
        pose = None
        try:
            transform = self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, Time()
            )
            if (
                transform.header.frame_id != self.odom_frame or
                transform.child_frame_id != self.base_frame
            ):
                raise ValueError("unexpected TF frames")
            q = transform.transform.rotation
            pose = Pose2D(
                stamp=(
                    transform.header.stamp.sec +
                    transform.header.stamp.nanosec * 1e-9
                ),
                x=transform.transform.translation.x,
                y=transform.transform.translation.y,
                yaw=quaternion_yaw(q),
            )
        except (TransformException, ValueError):
            pass

        estimate = self.estimator.step(pose, now_sec)
        heartbeat_valid, self.last_valid_tf_stamp = validity_heartbeat(
            estimate, pose.stamp if pose is not None else None,
            now_sec, self.last_valid_tf_stamp, self.estimator.max_age_sec,
        )
        self.valid_pub.publish(Bool(data=heartbeat_valid))
        # A second poll of a fresh 10 Hz TF is healthy, although it must not
        # produce a duplicate Odometry sample or an invalidity warning.
        report_reason = "ok" if heartbeat_valid else estimate.reason
        if report_reason != self.last_reason:
            if heartbeat_valid:
                self.get_logger().info("TF odometry valid")
            elif report_reason != "warming_up":
                self.get_logger().warn(f"TF odometry invalid: {report_reason}")
            self.last_reason = report_reason
        if not estimate.valid:
            return

        msg = Odometry()
        msg.header = transform.header
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = transform.transform.translation.x
        msg.pose.pose.position.y = transform.transform.translation.y
        msg.pose.pose.position.z = transform.transform.translation.z
        msg.pose.pose.orientation = transform.transform.rotation
        msg.twist.twist.linear.x = estimate.vx
        msg.twist.twist.linear.y = estimate.vy
        msg.twist.twist.angular.z = estimate.wz
        # No measured covariance model yet. Do not report false certainty.
        for diagonal in (0, 7, 14, 21, 28, 35):
            msg.pose.covariance[diagonal] = 1000.0
            msg.twist.covariance[diagonal] = 1000.0
        self.odom_pub.publish(msg)


def main():
    rclpy.init()
    node = TfBodyOdomPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
