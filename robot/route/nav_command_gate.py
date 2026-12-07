import json, time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import Bool, String
from nav_gate_core import NavigationGate

class GateNode(Node):

    def __init__(self):
        super().__init__('nav_command_gate')
        self.core = NavigationGate(allow_yaw=True)
        self.out = self.create_publisher(Twist, 'desired_body_velocity', 1)
        self.status = self.create_publisher(String, 'nav_gate_status', 1)
        self.estop = self.create_publisher(Bool, 'emergency_stop', 1)
        self.create_subscription(Twist, 'nav_raw', self.command, 1)
        self.create_subscription(String, 'escape_begin', lambda m:self.core.begin_escape(m.data,time.monotonic()), 1)
        self.create_subscription(TwistStamped, 'escape_raw', self.escape_command, 1)
        self.create_subscription(Bool, 'route_pause', lambda m: self.core.pause(time.monotonic()) if m.data else self.core.resume(time.monotonic()), 1)
        self.create_subscription(Bool, 'session_reset', lambda m: self.core.reset_after_stop(time.monotonic()) if m.data else None, 1)
        self.create_subscription(Bool, 'session_enable', lambda m: self.core.start(time.monotonic()) if m.data else self.core.cancel(), 1)
        for (topic, name) in [('control_armed', 'armed'), ('navigation_valid', 'localization')]:
            self.create_subscription(Bool, topic, lambda m, key=name: self.core.gate(key, m.data, time.monotonic()), 1)
        self.create_subscription(String, 'scan_gate_state', lambda m: self.core.gate('scan', m.data == 'ready:ok', time.monotonic()), 1)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def command(self, m):
        if any((v != 0.0 for v in (m.linear.z, m.angular.x, m.angular.y))):
            if self.core.mode == 'running':
                self.core.stop('unsupported_axis')
            return
        self.core.command(m.linear.x, m.linear.y, m.angular.z, time.monotonic())

    def escape_command(self, m):
        v=m.twist
        age=self.get_clock().now().nanoseconds/1e9-(m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
        if not -.1<=age<=.20 or any(x!=0. for x in (v.linear.y,v.linear.z,v.angular.x,v.angular.y,v.angular.z)):
            if self.core.mode=='escaping':self.core.stop('invalid_escape_command')
            return
        self.core.escape_command(m.header.frame_id,v.linear.x,time.monotonic())

    def tick(self):
        (v, state) = self.core.tick(time.monotonic())
        m = Twist()
        m.linear.x = v
        m.angular.z = self.core.desired_yaw if self.core.mode=='running' else 0.
        self.out.publish(m)
        self.status.publish(String(data=json.dumps({'state': state, 'mode': self.core.mode, 'desired': v, 'escape_token':self.core.escape_token})))
        if self.core.mode == 'closed' and state not in ('cancelled','armed_closed'):
            self.estop.publish(Bool(data=True))

def main():
    rclpy.init()
    n = GateNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            n.out.publish(Twist())
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == '__main__':
    main()
