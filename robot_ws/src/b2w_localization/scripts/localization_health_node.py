#!/usr/bin/env python3
"""Combine AMCL observable health and local odometry for the safety monitor.

No motor commands, initial poses or TF are published. During startup only,
up to 20 no-motion update requests allow AMCL to settle while stationary.
A fault after readiness latches until the stack is stopped and restarted.
"""
import math
import time
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage
from localization_health import LocalizationHealth, ScanAlignment


def stamp(s):
    return s.sec+s.nanosec*1e-9


def source_ns(s):
    return s.sec * 1_000_000_000 + s.nanosec


def yaw(q):
    values=(q.x,q.y,q.z,q.w)
    norm=sum(v*v for v in values)
    if not all(math.isfinite(v) for v in values) or not .9<=norm<=1.1:
        raise ValueError('invalid quaternion')
    x,y,z,w=(v/math.sqrt(norm) for v in values)
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))


class LocalizationHealthNode(Node):
    def __init__(self):
        super().__init__('localization_health')
        amcl_yaml = Path(get_package_share_directory('b2w_localization')) / 'config/amcl.yaml'
        amcl = yaml.safe_load(amcl_yaml.read_text())['amcl']['ros__parameters']
        distance, turn = float(amcl['update_min_d']), float(amcl['update_min_a'])
        if not all(math.isfinite(v) and v >= 0 for v in (distance, turn)):
            raise ValueError('Invalid AMCL motion thresholds')
        self.gate=LocalizationHealth(distance, turn);self.last_ros=None;self.last_reason=None
        self.alignment = ScanAlignment()
        self.sources={};self.update_count=0;self.update_future=None;self.last_update=0.
        self.settle_updates=int(self.declare_parameter('settle_updates',20).value)
        if not 0<=self.settle_updates<=20:raise ValueError('settle_updates must be 0..20')
        self.valid=self.create_publisher(Bool,'/b2w_nav/navigation_valid',10)
        self.reason=self.create_publisher(String,'/b2w_nav/navigation_health',10)
        self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',self.pose,10)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.initial,10)
        self.create_subscription(LaserScan,'/scan_localization',self.scan,qos_profile_sensor_data)
        self.create_subscription(TFMessage,'/tf',self.transforms,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/b2w_nav/odom',self.motion,10)
        self.create_subscription(Bool,'/b2w_nav/odom_valid',lambda m:self.gate.odom(time.monotonic(),m.data),10)
        self.updates=self.create_client(Empty,'/request_nomotion_update')
        self.timer=self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now_ros(self):return self.get_clock().now().nanoseconds*1e-9

    def initial(self,m):
        self.gate.reinitialize();self.update_count=0
        self.alignment.pending.clear()

    def pose(self,m):
        try:
            if m.header.frame_id!='map':raise ValueError('frame')
            p=m.pose.pose
            if not math.isfinite(p.position.x) or not math.isfinite(p.position.y):raise ValueError('position')
            yaw(p.orientation)
            c=m.pose.covariance
            if not math.isfinite(c[6]) or abs(c[1]-c[6])>1e-6:raise ValueError('asymmetric covariance')
            now = time.monotonic()
            previous = self.gate.pose_stamp
            self.gate.pose(now,stamp(m.header.stamp),(c[0],c[1],c[7],c[35]),self.now_ros())
            if self.gate.pose_ok and self.gate.pose_stamp != previous:
                self.alignment.submit('pose', source_ns(m.header.stamp), now)
                self.alignment.drain(self.gate, now)
        except ValueError:self.gate.pose_ok=False;self.gate.fail('pose_malformed')

    def scan(self, m):
        if not -.1 <= self.now_ros() - stamp(m.header.stamp) <= .6:
            return
        now = time.monotonic()
        self.alignment.submit('scan', source_ns(m.header.stamp), now)
        self.alignment.drain(self.gate, now)

    def transforms(self,m):
        for tr in m.transforms:
            if (tr.header.frame_id, tr.child_frame_id) == ('odom', 'base_link'):
                now = time.monotonic()
                p = tr.transform.translation
                try:
                    if not all(math.isfinite(v) for v in (p.x, p.y)):
                        raise ValueError('position')
                    self.alignment.transform(source_ns(tr.header.stamp), (p.x, p.y, yaw(tr.transform.rotation)), now)
                    self.alignment.drain(self.gate, now)
                except ValueError:
                    self.gate.fail('odom_tf_malformed')
                continue
            if tr.header.frame_id!='map' or tr.child_frame_id!='odom':continue
            try:
                now=time.monotonic()
                p=tr.transform.translation
                self.gate.transform(now,stamp(tr.header.stamp),(p.x,p.y,yaw(tr.transform.rotation)),self.now_ros())
            except ValueError:self.gate.fail('map_tf_malformed')

    def motion(self,m):
        try:
            if m.header.frame_id!='odom' or m.child_frame_id!='base_link':raise ValueError('frame')
            p=m.pose.pose
            self.gate.motion(time.monotonic(),(p.position.x,p.position.y,yaw(p.orientation)))
        except ValueError:self.gate.fail('odom_malformed')

    def tick(self):
        now=time.monotonic();ros=self.now_ros()
        if self.last_ros is not None and ros<self.last_ros:self.gate.fail('ros_clock_rollback')
        self.last_ros=ros
        if self.count_publishers('/amcl_pose')>1:self.gate.fail('multiple_amcl_publishers')
        self.alignment.drain(self.gate, now)
        ok,reason=self.gate.evaluate(now)
        self.valid.publish(Bool(data=ok))
        if reason!=self.last_reason:
            self.reason.publish(String(data=reason))
            self.get_logger().info('Navigation health: '+reason)
            self.last_reason=reason
        if self.update_future is not None and self.update_future.done():
            self.update_future=None
        # Only initial convergence, never periodically tighten covariance during navigation.
        if (not self.gate.ready and not self.gate.fault and self.gate.pose_time is not None
                and self.update_count<self.settle_updates and now-self.last_update>=1.
                and self.update_future is None and self.updates.service_is_ready()):
            self.update_future=self.updates.call_async(Empty.Request())
            self.update_count+=1;self.last_update=now


def main():
    rclpy.init();node=LocalizationHealthNode()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
