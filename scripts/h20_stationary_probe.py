"""H20-side read-only stationary check. Stream this source over authenticated SSH."""
import math
import time


class StationaryWindow:
    def __init__(self):
        self.armed = self.odom = None
        self.armed_rx = self.odom_rx = self.odom_stamp = None
        self.armed_count = self.odom_count = 0
        self.since = self.origin = None

    def observe_armed(self, value, received):
        if self.armed_rx is not None and received - self.armed_rx > .5:
            self.since = None
        self.armed = value
        self.armed_rx = received
        self.armed_count += 1

    def observe_odom(self, stamp_ns, pose, speed, turn_rate, received):
        self.odom_count += 1
        if self.odom_stamp is not None and stamp_ns <= self.odom_stamp:
            self.since = None
            self.odom = None
            return
        if self.odom_rx is not None and received - self.odom_rx > .5:
            self.since = None
        self.odom = (pose, speed, turn_rate)
        self.odom_stamp = stamp_ns
        self.odom_rx = received

    def evaluate(self, now, ros_ns):
        arm_age = None if self.armed_rx is None else now - self.armed_rx
        odom_age = None if self.odom_rx is None else now - self.odom_rx
        stamp_age = None if self.odom_stamp is None else (ros_ns - self.odom_stamp) / 1e9
        reason = None
        if arm_age is None or arm_age > .5:
            reason = '缺少 0.5 秒内的控制使能状态'
        elif self.armed:
            reason = '控制仍已使能'
        elif odom_age is None or odom_age > .5:
            reason = '缺少 0.5 秒内的机载里程计'
        elif self.odom is None or self.odom_stamp <= 0 or not -.1 <= stamp_age <= .5:
            reason = '里程计时间未推进或机载 ROS 时间戳过期'
        else:
            pose, speed, turn = self.odom
            if not all(math.isfinite(v) for v in (*pose, speed, turn)):
                reason = '里程计包含无效数值'
            elif speed > .015 or abs(turn) > .03:
                reason = '机身仍在运动'
            elif self.since is not None:
                angle = pose[2] - self.origin[2]
                if (math.dist(pose[:2], self.origin[:2]) >= .04 or
                        abs(math.atan2(math.sin(angle), math.cos(angle))) >= math.radians(3)):
                    reason = '停稳窗口内机身位置或方向变化'
        if reason:
            self.since = None
        elif self.since is None:
            self.since, self.origin = now, self.odom[0]
        stable = now - self.since if self.since is not None else 0.
        ready = stable >= 2.
        return dict(ready=ready, reason=reason or ('已连续停稳并失能' if ready else '等待连续停稳两秒'),
                    checked_monotonic=now, observed_ros_ns=ros_ns, stable_seconds=stable,
                    armed=self.armed, armed_count=self.armed_count, odom_count=self.odom_count,
                    armed_age=arm_age, odom_receipt_age=odom_age, odom_source_age=stamp_age,
                    odom_speed_mps=self.odom[1] if self.odom and math.isfinite(self.odom[1]) else None,
                    yaw_rate_radps=self.odom[2] if self.odom and math.isfinite(self.odom[2]) else None,
                    valid_until_monotonic=now + .5 - max(arm_age, odom_age, stamp_age) if ready else None)


def stationary_sample(timeout=12):
    import rclpy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from types import SimpleNamespace

    class ReadOnlyNode(Node):
        def create_publisher(self, msg_type, topic, *args, **kwargs):
            # Humble otherwise publishes a parameter event during node creation.
            if topic == '/parameter_events':
                return SimpleNamespace(publish=lambda event: None)
            raise RuntimeError('停稳观察节点不允许创建发布端')

    rclpy.init(args=[])
    node = ReadOnlyNode('h20_relocalize_stop_check', enable_rosout=False,
                        start_parameter_services=False)
    watch = StationaryWindow()

    def odom(msg):
        p, v, t = msg.pose.pose, msg.twist.twist, msg.header.stamp
        q = p.orientation
        norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        yaw = (math.atan2(2*(q.w*q.z + q.x*q.y), norm2 - 2*(q.y*q.y + q.z*q.z))
               if norm2 > 0 and math.isfinite(norm2) else float('nan'))
        watch.observe_odom(t.sec*10**9 + t.nanosec, (p.position.x, p.position.y, yaw),
                           math.hypot(v.linear.x, v.linear.y), v.angular.z, time.monotonic())

    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(Bool, '/b2w_nav/control_armed',
                             lambda m: watch.observe_armed(m.data, time.monotonic()), qos)
    node.create_subscription(Odometry, '/b2w_nav/odom', odom, qos)
    deadline = time.monotonic() + timeout
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=.03)
            now = time.monotonic()
            result = watch.evaluate(now, node.get_clock().now().nanoseconds)
            if result['ready'] or now >= deadline:
                result['publisher_count'] = len(tuple(node.publishers))
                return result
    finally:
        node.destroy_node()
        rclpy.shutdown()
