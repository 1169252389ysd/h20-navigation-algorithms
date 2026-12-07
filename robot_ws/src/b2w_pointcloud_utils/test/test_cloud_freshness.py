import os,signal,subprocess,time
from pathlib import Path
os.environ['ROS_LOCALHOST_ONLY']='1';os.environ['ROS_DOMAIN_ID']='229'
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan,PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from rcl_interfaces.srv import GetParameters
P=Path(__file__).resolve().parents[3]
p=subprocess.Popen([str(P/'install/b2w_pointcloud_utils/lib/b2w_pointcloud_utils/reliable_pointcloud_to_laserscan'),'--ros-args','-p','queue_size:=1','-p','max_cloud_age_sec:=0.35','-p','target_frame:=rslidar'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
rclpy.init();n=rclpy.create_node('cloud_freshness_test');pub=n.create_publisher(PointCloud2,'cloud_in',50);seen=[];n.create_subscription(LaserScan,'scan',lambda m:seen.append(m.header.stamp.sec*10**9+m.header.stamp.nanosec),qos_profile_sensor_data)
def spin(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
def send(stamp):
 h=Header();h.frame_id='rslidar';h.stamp.sec=stamp//10**9;h.stamp.nanosec=stamp%10**9;pub.publish(point_cloud2.create_cloud_xyz32(h,[(1.,0.,0.)]));spin(.08)
try:
 spin(.6);assert pub.get_subscription_count()==1
 gp=n.create_client(GetParameters,'/pointcloud_to_laserscan/get_parameters');assert gp.wait_for_service(timeout_sec=2)
 q=GetParameters.Request();q.names=['queue_size','max_cloud_age_sec'];future=gp.call_async(q)
 end=time.monotonic()+2
 while not future.done() and time.monotonic()<end:spin(.02)
 assert future.done() and future.result().values[0].integer_value==1
 assert future.result().values[1].double_value==.35
 send(time.time_ns()-10**9);assert not seen,'old cloud published'
 send(time.time_ns()+10**9);assert not seen,'future cloud published'
 good=time.time_ns()-120_000_000;send(good);assert seen==[good],seen
 send(good);assert seen==[good],'duplicate published'
 send(good-10_000_000);assert seen==[good],'out of order published'
 newest=time.time_ns()-120_000_000;send(newest);assert seen==[good,newest],'fresh recovery failed'
 print('PASS: latest queue=1, stale/future/duplicate/backwards dropped, original fresh stamps preserved')
finally:
 n.destroy_node();rclpy.shutdown()
 if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 p.wait(timeout=4)
