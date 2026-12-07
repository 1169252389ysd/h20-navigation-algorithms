"""Localhost-only regression; no sport request publisher or control bridge."""
import os,signal,subprocess,time
from pathlib import Path
os.environ['ROS_LOCALHOST_ONLY']='1';os.environ['ROS_DOMAIN_ID']='228'
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan,Imu
from std_msgs.msg import Bool,String
P=Path(__file__).resolve().parents[3]
binary=os.environ.get('SAFETY_BINARY',str(P/'install/b2w_safety/lib/b2w_safety/safety_monitor'))
p=subprocess.Popen([binary,'--ros-args','-p','require_scan:=true','-p','scan_pause_sec:=0.25','-p','scan_timeout_sec:=0.6','-p','scan_max_age_sec:=0.35','-p','imu_topic:=/imu'],stdout=open(os.environ.get('SAFETY_TEST_LOG','/tmp/b2w_scan_recovery_test.log'),'w'),stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init();n=rclpy.create_node('recovery_regression');scan=n.create_publisher(LaserScan,'/scan',10);imu=n.create_publisher(Imu,'/imu',10);cmd=n.create_publisher(Twist,'/cmd_vel',10);resume=n.create_publisher(Bool,'/scan_resume',10);values=[];states=[];estops=[]
n.create_subscription(Twist,'/cmd_vel_safe',lambda m:values.append((time.monotonic(),m.linear.x)),10);n.create_subscription(String,'/scan_gate_state',lambda m:states.append(m.data),10);n.create_subscription(Bool,'/emergency_stop',lambda m:estops.append(m.data),10)
def publish_scan(age=.12):
 m=LaserScan();ns=time.time_ns()-int(age*1e9);m.header.stamp.sec=ns//10**9;m.header.stamp.nanosec=ns%10**9;m.range_min=.5;m.range_max=20.;m.ranges=[5.];scan.publish(m)
def pump(sec,scans=True,speed=.2):
 end=time.monotonic()+sec;next_scan=0
 while time.monotonic()<end:
  if scans and time.monotonic()>next_scan:publish_scan();next_scan=time.monotonic()+.1
  m=Imu();m.linear_acceleration.z=9.81;imu.publish(m)
  if speed is not None:m=Twist();m.linear.x=speed;cmd.publish(m)
  for _ in range(8):rclpy.spin_once(n,timeout_sec=0)
  time.sleep(.01)
try:
 pump(.9);assert any(v>.1 for _,v in values),'startup did not release'
 # Establish a valid but already 220ms-old scan; header age must stop output
 # before the 250ms arrival timeout, not only at the next scan callback.
 pump(.13,False);publish_scan(.22);values.clear();begin=time.monotonic();pump(.21,False)
 tail=[v for t,v in values if t-begin>.16];assert tail and all(abs(v)<.001 for v in tail),f'continuous header age failed: {tail}'
 assert not any(estops),'short delay must not latch'
 values.clear();pump(.45,True);assert values and all(abs(v)<.001 for _,v in values),'resumed without approval / used cached command'
 assert any(s.startswith('waiting_resume') for s in states),states
 # A resume request while nonneutral must be rejected.
 resume.publish(Bool(data=True));values.clear();pump(.15);assert all(abs(v)<.001 for _,v in values),'nonneutral resume accepted'
 pump(.12,True,0.);resume.publish(Bool(data=True));values.clear();pump(.12,True,None)
 assert all(abs(v)<.001 for _,v in values),'old command replayed after resume'
 pump(.2,True,.2);assert any(v>.1 for _,v in values),'fresh command did not pass after approved recovery'
 values.clear();pump(.8,False);assert any(estops),'long outage did not latch'
 resume.publish(Bool(data=True));values.clear();pump(.45,True,0.);pump(.15,True,.2)
 assert values and all(abs(v)<.001 for _,v in values),'hard latch resumed'
 print('PASS: continuous header age, controlled recovery, no cached command, hard timeout')
finally:
 n.destroy_node();rclpy.shutdown()
 if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 p.wait(timeout=4)
