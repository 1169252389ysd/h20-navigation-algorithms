"""Private navigation odometry: preserve pose/linear twist, derive yaw rate."""
import math,time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from yaw_rate import YawRate

class Feedback(Node):
 def __init__(self):
  super().__init__('navigation_yaw_feedback')
  self.rate=YawRate()
  self.out=self.create_publisher(Odometry,'steering_odom',10)
  self.create_subscription(Odometry,'odom',self.receive,qos_profile_sensor_data)

 def receive(self,m):
  stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  now=self.get_clock().now().nanoseconds*1e-9
  q=m.pose.pose.orientation
  vals=(q.x,q.y,q.z,q.w,stamp,now)
  if (m.header.frame_id!='odom' or m.child_frame_id!='base_link' or
      not all(math.isfinite(v) for v in vals) or stamp<=0 or
      not -.05<=now-stamp<=.25 or abs(sum(v*v for v in vals[:4])-1.)>.02):
   self.rate=YawRate();return
  # Duplicate samples must not reset a valid window or refresh freshness.
  if self.rate.last and stamp==self.rate.last[0]:return
  yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  try:rate=self.rate.update(stamp,yaw)
  except ValueError:self.rate=YawRate();return
  if rate is None:return
  m.twist.twist.angular.z=rate
  # Candidate uncertainty, not a calibrated covariance estimate.
  m.twist.covariance[35]=.04
  self.out.publish(m)

def main():
 rclpy.init();n=Feedback()
 try:rclpy.spin(n)
 except KeyboardInterrupt:pass
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
