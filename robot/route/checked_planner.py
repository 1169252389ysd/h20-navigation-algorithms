"""Map-frame planning proxy: Smac path -> exact endpoints -> full rectangular swept validity.

This node never publishes velocity, initialpose, or bridge enable requests.
"""
import json, math, threading, time, os
from pathlib import Path as FilePath
from recovery_policy import recoverable
import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import ComputePathToPose
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from route_geometry import Grid, condition_path, pose_from_transform

class CheckedPlanner(Node):
 def __init__(self):
  super().__init__('checked_planner');self.group=ReentrantCallbackGroup();self.lock=threading.Lock();self.busy=False;self.active=None;self.grid=None;self.grid_at=0.;self.snapshot_at=0.
  self.snapshot_dir=self.declare_parameter("failure_snapshot_dir",os.environ.get("ROS_LOG_DIR","")).value
  self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
  self.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.costmap,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL),callback_group=self.group)
  self.status=self.create_publisher(String,'/b2w_nav/path_status',10)
  self.display=self.create_publisher(Path,'/b2w_nav/checked_plan',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  self.raw=ActionClient(self,ComputePathToPose,'/compute_path_to_pose',callback_group=self.group)
  self.server=ActionServer(self,ComputePathToPose,'/compute_path_to_pose_checked',self.execute,goal_callback=self.accept,cancel_callback=self.cancel,callback_group=self.group)

 def costmap(self,m):
  try:
   if m.header.frame_id!='map':raise ValueError('costmap frame must be map')
   q=m.info.origin.orientation
   _,_,a=pose_from_transform(0,0,q.x,q.y,q.z,q.w)
   data=np.array(m.data).reshape((m.info.height,m.info.width))
   grid=Grid(data,m.info.resolution,(m.info.origin.position.x,m.info.origin.position.y),origin_yaw=a)
   stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
   with self.lock:self.grid=grid;self.grid_at=time.monotonic();self.grid_stamp=stamp
  except (ValueError,TypeError) as e:
   with self.lock:self.grid=None
   self.status.publish(String(data=json.dumps({'state':'invalid_costmap','reason':str(e)})))

 def accept(self,request):
  with self.lock:
   if self.busy or request.goal.header.frame_id!='map':return GoalResponse.REJECT
   self.busy=True
  return GoalResponse.ACCEPT

 def cancel(self,handle):
  with self.lock:active=self.active
  if active is not None:active.cancel_goal_async()
  return CancelResponse.ACCEPT

 async def execute(self,handle):
  result=ComputePathToPose.Result()
  try:
   goal=handle.request.goal;v=goal.pose;q=v.orientation
   endpoint=pose_from_transform(v.position.x,v.position.y,q.x,q.y,q.z,q.w)
   current=self.buffer.lookup_transform('map','base_link',rclpy.time.Time())
   stamp=current.header.stamp.sec+current.header.stamp.nanosec*1e-9
   now=self.get_clock().now().nanoseconds/1e9
   if not -.1<=now-stamp<=.35:raise ValueError('stale map pose')
   v=current.transform;q=v.rotation
   start=pose_from_transform(v.translation.x,v.translation.y,q.x,q.y,q.z,q.w)
   if not self.raw.server_is_ready():raise ValueError('planner not ready')
   g=ComputePathToPose.Goal();g.goal=goal;g.planner_id='GridBased';g.use_start=True
   g.start=PoseStamped();g.start.header.frame_id='map';g.start.header.stamp=self.get_clock().now().to_msg()
   g.start.pose.position.x=start[0];g.start.pose.position.y=start[1];g.start.pose.orientation.z=math.sin(start[2]/2);g.start.pose.orientation.w=math.cos(start[2]/2)
   active=await self.raw.send_goal_async(g)
   with self.lock:self.active=active if active.accepted else None
   if not active.accepted:raise ValueError('raw planner rejected goal')
   if handle.is_cancel_requested:await active.cancel_goal_async()
   response=await active.get_result_async()
   if handle.is_cancel_requested:handle.canceled();return result
   with self.lock:grid=self.grid;age=time.monotonic()-self.grid_at;grid_stamp=getattr(self,'grid_stamp',0)
   age_ros=self.get_clock().now().nanoseconds/1e9-grid_stamp
   if grid is None or age>1.5 or not -.1<=age_ros<=1.5:raise ValueError('costmap stale or unavailable')
   if response.status!=4:raise ValueError('raw planner failed')
   raw=[pose_from_transform(p.pose.position.x,p.pose.position.y,p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w) for p in response.result.path.poses]
   checked=condition_path(raw,start,endpoint,grid,transition=handle.request.planner_id=='WaypointTransition')
   path=Path();path.header.frame_id='map';path.header.stamp=self.get_clock().now().to_msg()
   for x,y,a in checked['poses']:
    p=PoseStamped();p.header=path.header;p.pose.position.x=x;p.pose.position.y=y;p.pose.orientation.z=math.sin(a/2);p.pose.orientation.w=math.cos(a/2);path.poses.append(p)
   if handle.is_cancel_requested:handle.canceled();return result
   result.path=path;self.display.publish(path)
   self.status.publish(String(data=json.dumps({'state':'path_ready','kind':checked['kind'],'poses':len(path.poses),'start_map':start,'goal_map':endpoint,'endpoint_error_m':0.,'collision_authority':checked['collision_authority']})))
   handle.succeed()
  except Exception as e:
   event={'state':'path_rejected','reason':str(e),'recoverable':recoverable(str(e))}
   if 'start' in locals():event['start_map']=start
   if 'endpoint' in locals():event['goal_map']=endpoint
   if event['recoverable'] and self.snapshot_dir and 'grid' in locals() and grid is not None and time.monotonic()-self.snapshot_at>5.:
    try:
     folder=FilePath(self.snapshot_dir);folder.mkdir(parents=True,exist_ok=True)
     dest=folder/('rejected_costmap_'+str(time.time_ns())+'.npz')
     np.savez_compressed(dest,data=grid.data,resolution=grid.res,origin=grid.origin,start=start,goal=endpoint,raw=locals().get("raw",[]))
     event['costmap_snapshot']=str(dest);self.snapshot_at=time.monotonic()
    except OSError as ex:event['snapshot_error']=str(ex)
   self.status.publish(String(data=json.dumps(event)))
   if handle.is_cancel_requested:handle.canceled()
   else:handle.abort()
  finally:
   with self.lock:self.busy=False;self.active=None
  return result

def main():
 rclpy.init();n=CheckedPlanner();ex=MultiThreadedExecutor(num_threads=3);ex.add_node(n)
 try:ex.spin()
 except KeyboardInterrupt:pass
 finally:
  ex.shutdown();n.destroy_node()
  if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
