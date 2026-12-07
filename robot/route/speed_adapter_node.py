#!/usr/bin/env python3
"""Forward-only experimental adapter. Disabled unless explicitly opted in."""
from dataclasses import asdict
import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from manual_pause_policy import is_soft_stop, STOP_CONFIRM_TIMEOUT

from steering_core import SteeringAdapter as SpeedAdapter
from motion_limits import API_FORWARD_MAX, API_YAW_MAX, API_IN_PLACE_YAW_MAX


class SpeedAdapterNode(Node):
    def __init__(self):
        super().__init__('speed_adapter')
        self.enabled = self.declare_parameter('enabled', False).value
        self.core = SpeedAdapter()
        self.previous_state = None
        self.soft_stop_since = None
        self.disarm = self.create_publisher(Bool, 'control_enable', 1)
        self.create_service(Trigger, 'acknowledge_pause', self.acknowledge_pause)
        self.output = self.create_publisher(Twist, 'actuator_input', 1)
        self.status = self.create_publisher(String, 'adapter_status', 1)
        self.estop = self.create_publisher(Bool, 'emergency_stop', 1)
        self.create_subscription(Twist, 'desired_body_velocity', self.command, 1)
        self.create_subscription(Odometry, 'steering_odom', self.feedback, qos_profile_sensor_data)
        self.create_subscription(Bool, 'control_armed',
                                 lambda m: self.core.gate('armed', m.data, time.monotonic()), 1)
        self.create_subscription(Bool, 'navigation_valid',
                                 lambda m: self.core.gate('localization', m.data, time.monotonic()), 1)
        self.create_subscription(String, 'scan_gate_state',
                                 lambda m: self.core.gate('scan', m.data == 'ready:ok', time.monotonic()), 1)
        self.create_subscription(Bool, 'emergency_stop',
                                 lambda m: self.core.fail('external_estop') if m.data else None, 1)
        # A frozen ROS clock must not freeze stale-input/feedback stopping.
        self.timer_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.05, self.tick, clock=self.timer_clock)
        self.get_logger().info(f'Forward/steering candidate enabled={self.enabled}; API caps vx={API_FORWARD_MAX:.2f}, mixed yaw={API_YAW_MAX:.2f}, zero-translation yaw={API_IN_PLACE_YAW_MAX:.2f}')

    def command(self, msg):
        if not self.enabled:
            return
        unused = (msg.linear.z, msg.angular.x, msg.angular.y)
        if any(not math.isfinite(v) or abs(v) > 1e-9 for v in unused):
            self.core.fail('unsupported_desired_axis')
            return
        self.core.command(msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic())

    def feedback(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            if self.core.armed():
                self.core.fail('wrong_odometry_frame')
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v = msg.twist.twist
        self.core.feedback(v.linear.x, v.linear.y, v.angular.z, stamp,
                           self.get_clock().now().nanoseconds * 1e-9, time.monotonic())

    def acknowledge_pause(self, request, response):
        response.success=self.core.acknowledge_pause(time.monotonic(),self.get_clock().now().nanoseconds*1e-9)
        response.message='paused stop acknowledged; still disarmed' if response.success else 'need fresh stopped feedback, disarmed control and healthy sensors; hard faults cannot reset'
        return response

    def tick(self):
        msg = Twist()
        if not self.enabled:
            self.output.publish(msg)
            self.status.publish(String(data='{"state":"disabled"}'))
            return
        result = self.core.tick(time.monotonic(), self.get_clock().now().nanoseconds * 1e-9)
        msg.linear.x = result.actuator_input
        msg.angular.z = result.angular_input
        self.output.publish(msg)
        if result.stop and is_soft_stop(result.state):
            # A controlled stop keeps services alive and latches only the adapter.
            # Bridge disarm emits STOP without setting its emergency-stop latch.
            self.disarm.publish(Bool(data=False))
            now=time.monotonic()
            if self.soft_stop_since is None:self.soft_stop_since=now
            if now-self.soft_stop_since>STOP_CONFIRM_TIMEOUT and not self.core.stopped_fresh(now,self.get_clock().now().nanoseconds*1e-9):
                self.core.fail('pause_stop_unconfirmed')
                self.estop.publish(Bool(data=True))
        elif result.stop:
            self.estop.publish(Bool(data=True))
        else:self.soft_stop_since=None
        record = asdict(result)
        record['steady_sec'] = time.monotonic()
        self.status.publish(String(data=json.dumps(record, allow_nan=False)))
        if result.state != self.previous_state:
            self.get_logger().info(f'Adapter: {result.state}')
            self.previous_state = result.state


def main():
    rclpy.init()
    node = SpeedAdapterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Delivery on shutdown is best effort; downstream timeout remains required.
        if rclpy.ok():
            node.output.publish(Twist())
            if node.enabled and node.core.armed():
                node.estop.publish(Bool(data=True))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
