"""One bounded arbitrary-heading route; real API is opt-in at the launch boundary.

The ROS action exposed to RViz is standard NavigateToPose. Execution is
forwarded to Nav2 BT only after a checked path and fresh map-frame pose.
The existing one-shot gate/bridge time limits are retained, never rearmed.
"""
import json, math, os, threading, time
from pathlib import Path
from waypoint_transition import heading_tolerance, is_intermediate
import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, PointStamped, TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from std_msgs.msg import Bool, String, Empty
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener
from route_geometry import pose_from_transform, wrap, Grid
from straight_escape import propose_escape, valid_remaining, EscapeProgress, ESCAPE_TIMEOUT, EscapeBudget
from route_policy import validate_goal, path_budget, RouteGuard, validate_request_owners, RequestAudit
from goal_policy import position_error, stopped_and_disarmed, confirm_goal_stop
from recovery_policy import recoverable
from ui_cancel_reuse import cancelled_session_reusable
from manual_pause_policy import is_soft_stop, STOP_CONFIRM_TIMEOUT

from auto_resume_policy import AutoResumeBudget

class GoalSession(Node):
 def __init__(self):
  super().__init__('rviz_goal_session')
  self.mode=self.declare_parameter('execution_mode','simulation').value
  self.external_gids=json.loads(self.declare_parameter('isolated_external_gids_json','[]').value)
  self.optional_gids=json.loads(os.environ.get('B2W_OPTIONAL_REQUEST_GIDS_JSON','[]'))
  self.external_control_seen=False
  self.request_audit=RequestAudit();self.request_audit_error=None
  if self.mode not in ('simulation','isolated','real'):raise RuntimeError('invalid execution mode')
  if self.mode=='simulation' and (os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='103'):raise RuntimeError('simulation requires localhost Domain103')
  if self.mode!='simulation' and os.environ.get('ROS_DOMAIN_ID')!='0':raise RuntimeError('H20 requires Domain0')
  self.max_route=float(self.declare_parameter('max_route_m',35.).value)
  self.max_seconds=float(self.declare_parameter('max_session_sec',900.).value)
  self.pause_limit=float(self.declare_parameter('max_obstacle_pause_sec',90.).value)
  if not 1<=self.pause_limit<=90:raise RuntimeError('invalid pause limit')
  self.recovery_reason=None;self.recovery_at=0.
  self.escape_enabled=bool(self.declare_parameter('enable_straight_escape',False).value)
  self.escape_used=False;self.escape_grid=None
  self.escape_begin=self.create_publisher(String,'/b2w_nav/escape_begin',1)
  self.escape_raw=self.create_publisher(TwistStamped,'/b2w_nav/escape_raw',1)
  if not 0.1<=self.max_route<=35 or not 1<=self.max_seconds<=900:raise RuntimeError('invalid bounded route configuration')
  self.gate_status=None;self.guard=None;self.path_stamp=0.;self.motion_started=None;self.sport=None;self.api_error=None;self.request_ids=set()
  if self.mode!='simulation':
   from unitree_go.msg import SportModeState
   from unitree_api.msg import Request,Response
   from rclpy.qos import qos_profile_sensor_data
   self.create_subscription(SportModeState,'/sportmodestate',lambda m:setattr(self,'sport',(int(m.mode),time.monotonic())),qos_profile_sensor_data)
   api='/api/sport/' if self.mode=='real' else '/b2w_dry_run/sport/'
   self.create_subscription(Request,api+'request',self.request_seen,100)
   self.create_subscription(Response,api+'response',self.response_seen,qos_profile_sensor_data)
   if self.mode=='isolated':
    self.create_subscription(Request,'/api/sport/request',self.external_request_seen,qos_profile_sensor_data)
  self.create_subscription(NavPath,'/b2w_nav/checked_plan',self.path_seen,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  self.group=ReentrantCallbackGroup();self.lock=threading.Lock();self.used=False;self.active=None;self.cancelled=False;self.gates={};self.odom=None;self.adapter=None
  self.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.escape_costmap,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL),callback_group=self.group)
  self.manual_wait=False;self.manual_deadline=0.;self.resume_event=threading.Event()
  self.auto_enabled=bool(self.declare_parameter('auto_resume_enabled',False).value);self.auto_budget=AutoResumeBudget();self.resume_origin='operator'
  self.resume_service=self.create_service(Trigger,'/b2w_nav/operator_resume',self.operator_resume,callback_group=self.group)
  self.adapter_ack=self.create_client(Trigger,'/b2w_nav/acknowledge_pause',callback_group=self.group)
  self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
  self.control=self.create_publisher(Bool,'/b2w_nav/control_enable',10)
  self.session=self.create_publisher(Bool,'/b2w_nav/session_enable',10)
  self.reset=self.create_publisher(Bool,'/b2w_nav/session_reset',10)
  self.create_subscription(String,'/b2w_nav/nav_gate_status',lambda m:setattr(self,'gate_status',(json.loads(m.data),time.monotonic())),10,callback_group=self.group)
  self.status=self.create_publisher(String,'/b2w_nav/task_status',10)
  self.pause_pub=self.create_publisher(Bool,'/b2w_nav/route_pause',10)
  self.create_subscription(String,'/b2w_nav/path_status',self.route_event,10,callback_group=self.group)
  self.create_subscription(String,'/b2w_nav/controller_hold',self.route_event,10,callback_group=self.group)
  self.marker=self.create_publisher(Marker,'/b2w_nav/task_marker',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  for topic,key,cls in [('navigation_valid','localization',Bool),('scan_gate_state','scan',String),('control_armed','armed',Bool)]:
   self.create_subscription(cls,'/b2w_nav/'+topic,lambda m,k=key:self.update(k,m.data=='ready:ok' if k=='scan' else m.data),10,callback_group=self.group)
  self.create_subscription(Odometry,'/b2w_nav/odom',self.on_odom,10,callback_group=self.group)
  self.create_subscription(String,'/b2w_nav/adapter_status',lambda m:setattr(self,'adapter',(json.loads(m.data),time.monotonic())),10,callback_group=self.group)
  self.create_subscription(Empty,'/b2w_nav/cancel',lambda _:self.cancel(None),10,callback_group=self.group)
  self.create_subscription(PointStamped,'/clicked_point',self.clicked,10,callback_group=self.group)
  self.create_subscription(PoseStamped,'/goal_pose',self.pose_goal,10,callback_group=self.group)
  self.planner=ActionClient(self,ComputePathToPose,'/compute_path_to_pose_checked',callback_group=self.group)
  self.navigator=ActionClient(self,NavigateToPose,'/b2w_nav/internal/navigate_to_pose',callback_group=self.group)
  self.self_client=ActionClient(self,NavigateToPose,'/navigate_to_pose',callback_group=self.group)
  self.server=ActionServer(self,NavigateToPose,'/navigate_to_pose',self.execute,goal_callback=self.accept,cancel_callback=self.cancel,callback_group=self.group)
  self.publish('idle','one_active_goal; next_goal_after_successful_stop')

 def escape_costmap(self,m):
  try:
   if m.header.frame_id!='map':raise ValueError('escape map frame')
   q=m.info.origin.orientation;_,_,a=pose_from_transform(0,0,q.x,q.y,q.z,q.w)
   g=Grid(np.array(m.data).reshape(m.info.height,m.info.width),m.info.resolution,(m.info.origin.position.x,m.info.origin.position.y),origin_yaw=a)
   stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
   self.escape_grid=(g,time.monotonic(),stamp)
  except (ValueError,TypeError):self.escape_grid=None

 def fresh_escape_grid(self):
  record=self.escape_grid
  if record is None:raise ValueError('escape costmap unavailable')
  g,received,stamp=record;age=self.get_clock().now().nanoseconds/1e9-stamp
  if time.monotonic()-received>1.5 or not -.1<=age<=1.5:raise ValueError('escape costmap stale')
  return g

 def wait_paused_stop(self,handle,deadline):
  stopped=None
  while True:
   self.paused_check(handle,deadline,True)
   gated=self.gate_status and self.gate_status[0]['mode']=='paused' and time.monotonic()-self.gate_status[1]<.25
   v=self.odom[0].twist.twist
   rate=self.adapter[0].get('measured_yaw_rate',float('inf')) if self.adapter else float('inf')
   if gated and math.hypot(v.linear.x,v.linear.y)<=.015 and abs(rate)<=.03:
    if stopped is None:stopped=time.monotonic()
    if time.monotonic()-stopped>=.4:return
   else:stopped=None
   time.sleep(.02)

 def try_straight_escape(self,handle,deadline):
  if not self.escape_enabled or self.escape_used:return False
  g=self.fresh_escape_grid();pose=self.pose('map');target=handle.request.pose.pose.position
  plan=propose_escape(g,pose,True,False,exit_target=(target.x,target.y))
  if plan is None:return False
  self.escape_used=True;budget=EscapeBudget(self.pose('odom'),time.monotonic())
  episode_end=min(deadline,budget.started+ESCAPE_TIMEOUT)
  while budget.begin(plan['distance'],time.monotonic()):
   if self.run_escape_segment(handle,episode_end,plan,budget):return True
   # A changed map stops the robot first. Rebaseline padding only after two
   # fresh safe plans agree while stopped; never waive physical body clearance.
   previous=None;stable_since=None;check_end=min(episode_end,time.monotonic()+2.)
   while time.monotonic()<check_end:
    self.paused_check(handle,episode_end,True)
    budget.observe(self.pose('odom'),time.monotonic())
    grid=self.fresh_escape_grid();pose=self.pose('map')
    if grid.clear_pose(pose):self.publish('escaped','stopped_and_padding_clear');return True
    candidate=propose_escape(grid,pose,True,False,exit_target=(target.x,target.y),max_distance=budget.remaining)
    if candidate is None:previous=None;stable_since=None
    elif previous is None or math.dist(candidate['end'][:2],previous['end'][:2])>.02:
     previous=candidate;stable_since=time.monotonic()
    elif time.monotonic()-stable_since>=.6:
     plan=candidate;break
    time.sleep(.05)
   else:return False
   self.publish('paused','escape_remaining_rechecked',remaining_budget_m=budget.remaining,elapsed_escape_s=time.monotonic()-budget.started)
  return False

 def run_escape_segment(self,handle,deadline,plan,budget):
  token=str(time.monotonic_ns());started=time.monotonic();local_deadline=deadline
  progress=EscapeProgress(self.pose('odom'),plan,started);blocked=False
  self.publish('escaping','forward_from_padding_overlap',distance_m=plan['distance'],target_mps=.05,segment=budget.attempts,remaining_budget_m=budget.remaining)
  self.escape_begin.publish(String(data=token))
  try:
   while not (self.gate_status and self.gate_status[0]['mode']=='escaping' and self.gate_status[0].get('escape_token')==token):
    self.paused_check(handle,min(local_deadline,started+1.),True);time.sleep(.01)
   while True:
    self.paused_check(handle,local_deadline,True)
    if self.gate_status is None or time.monotonic()-self.gate_status[1]>.25 or self.gate_status[0]['mode']!='escaping':raise ValueError('escape gate closed')
    current=self.pose('map');odom=self.pose('odom')
    budget.observe(odom,time.monotonic())
    state=progress.update(odom,time.monotonic())
    if state not in ('moving','complete'):raise ValueError(state)
    if abs(wrap(current[2]-plan['start'][2]))>math.radians(4):raise ValueError('escape map heading drift')
    grid=self.fresh_escape_grid()
    if not valid_remaining(grid,current,plan):
     # Keep the exact rejected frame, pose and previous overlap baseline.
     from pathlib import Path
     folder=Path(__file__).resolve().parent/'logs';folder.mkdir(exist_ok=True)
     np.savez_compressed(folder/f'escape_recheck_{time.time_ns()}.npz',data=grid.data,resolution=grid.res,origin=grid.origin,pose=current,plan=json.dumps(plan),odom=odom)
     blocked=True;break
    if state=='complete':break
    m=TwistStamped();m.header.frame_id=token;m.header.stamp=self.get_clock().now().to_msg();m.twist.linear.x=.05
    self.escape_raw.publish(m);time.sleep(.05)
  finally:
   # Pause takes command ownership away, including cached Nav2/escape messages.
   self.pause_pub.publish(Bool(data=True))
  self.wait_paused_stop(handle,min(deadline,time.monotonic()+3.))
  budget.observe(self.pose('odom'),time.monotonic())
  g=self.fresh_escape_grid()
  if blocked or not g.clear_pose(self.pose('map')):
   self.publish('paused','escape_corridor_changed' if blocked else 'escape_stopped_before_padded_clearance')
   return False
  self.publish('escaped','stopped_and_padding_clear')
  return True

 def route_event(self,m):
  try:v=json.loads(m.data)
  except (ValueError,TypeError):return
  if self.used and v.get('state') in ('path_rejected','controller_blocked') and recoverable(v.get('reason')):
   self.recovery_reason=v['reason'];self.recovery_at=time.monotonic()
   if self.motion_started is not None:self.pause_pub.publish(Bool(data=True))

 def paused_check(self,handle,deadline,armed):
  if handle.is_cancel_requested or self.cancelled:raise InterruptedError('cancelled')
  if time.monotonic()>=deadline:raise TimeoutError('obstacle pause deadline')
  self.healthy(armed=armed)

 def checked_plan(self,handle,request,deadline,armed):
  """Wait stopped for two fresh safe plans after a temporary rejection."""
  blocked=armed;good=0;pause_deadline=min(deadline,time.monotonic()+self.pause_limit)
  while True:
   self.paused_check(handle,pause_deadline,armed)
   self.recovery_reason=None
   g=ComputePathToPose.Goal();g.goal=request.pose;g.planner_id='WaypointTransition' if is_intermediate(request.behavior_tree) else 'GridBased'
   ph=self.wait(self.planner.send_goal_async(g),min(pause_deadline,time.monotonic()+8),handle)
   if not ph.accepted:raise ValueError('preflight planning rejected')
   self.active=ph
   rr=self.wait(ph.get_result_async(),min(pause_deadline,time.monotonic()+8),handle);self.active=None
   if rr.status==4:
    if not blocked:return rr
    good+=1
    if good>=2:return rr
   else:
    # Action result and diagnostic topic are separate deliveries.
    until=time.monotonic()+.15
    while self.recovery_reason is None and time.monotonic()<until:time.sleep(.01)
    if not recoverable(self.recovery_reason):raise ValueError('nonrecoverable planner failure')
    if not blocked:self.publish('paused',self.recovery_reason)
    blocked=True;good=0
   until=time.monotonic()+.6
   while time.monotonic()<until:
    self.paused_check(handle,pause_deadline,armed);time.sleep(.02)

 def request_seen(self,m):
  try:self.request_audit.observe(int(m.header.identity.api_id),int(m.header.identity.id),m.parameter,self.motion_started is not None)
  except (ValueError,TypeError) as e:self.request_audit_error=str(e)
  if self.motion_started is not None and m.header.identity.api_id!=1034:self.request_ids.add(m.header.identity.id)
 def external_request_seen(self,m):
  try:RequestAudit().observe(int(m.header.identity.api_id),int(m.header.identity.id),m.parameter,False)
  except (ValueError,TypeError):self.external_control_seen=True
 def response_seen(self,m):
  if m.header.identity.id in self.request_ids and m.header.status.code!=0:self.api_error='sport API rejected request'
 def path_seen(self,m):
  if self.guard is None:return
  try:
   pts=[]
   if m.header.frame_id!='map':raise ValueError('checked path frame')
   for p in m.poses:
    q=p.pose.orientation;pts.append(pose_from_transform(p.pose.position.x,p.pose.position.y,q.x,q.y,q.z,q.w))
   path_budget(pts,self.max_route,self.max_seconds);self.guard.set_path(pts);self.path_stamp=time.monotonic()
  except Exception as e:self.api_error=str(e)
 def check_owners(self):
  for topic in ['/b2w_nav/nav_raw','/b2w_nav/desired_body_velocity','/b2w_nav/actuator_input','/b2w_nav/escape_begin','/b2w_nav/escape_raw']:
   if self.count_publishers(topic)!=1:raise ValueError('missing or multiple command owners: '+topic)
  if self.mode!='simulation':
   validate_request_owners(self.get_publishers_info_by_topic('/api/sport/request'),self.mode,self.external_gids,self.optional_gids)
 def update(self,k,v):self.gates[k]=(v,time.monotonic())
 def on_odom(self,m):self.odom=(m,time.monotonic())
 def publish(self,state,reason='',**extra):
  record=json.dumps(dict(state=state,reason=reason,**extra));self.status.publish(String(data=record));self.get_logger().info(record)
  m=Marker();m.header.frame_id='base_link';m.header.stamp=self.get_clock().now().to_msg();m.ns='task';m.id=0;m.type=Marker.TEXT_VIEW_FACING;m.pose.orientation.w=1.;m.frame_locked=True;m.pose.position.y=1.;m.pose.position.z=1.2;m.scale.z=.18;m.color.r=.1;m.color.g=.8;m.color.b=.2;m.color.a=1.;m.text=state+': '+reason;self.marker.publish(m)
 def pose(self,frame):
  m=self.buffer.lookup_transform(frame,'base_link',rclpy.time.Time());v=m.transform;q=v.rotation
  age=self.get_clock().now().nanoseconds/1e9-(m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
  if not -.1<=age<=.35:raise ValueError('stale '+frame+' pose')
  return pose_from_transform(v.translation.x,v.translation.y,q.x,q.y,q.z,q.w)
 def healthy(self,armed=False,allow_soft=False):
  if self.request_audit_error:raise ValueError(self.request_audit_error)
  if self.external_control_seen:raise ValueError('external real control traffic during isolation')
  if self.adapter is None or time.monotonic()-self.adapter[1]>.25:raise ValueError('adapter stale')
  if self.adapter[0].get('stop') and not (allow_soft and is_soft_stop(self.adapter[0].get('state'))):
   raise ValueError('adapter stopped: '+str(self.adapter[0].get('state')))
  for key in ['localization','scan']+(['armed'] if armed else []):
   value,stamp=self.gates.get(key,(False,0))
   if not value or time.monotonic()-stamp>.25:raise ValueError(key+' not ready')
  if self.odom is None or time.monotonic()-self.odom[1]>.25:raise ValueError('odom stale')
  if self.api_error:raise ValueError(self.api_error)
  if self.mode!='simulation' and (self.sport is None or time.monotonic()-self.sport[1]>.25 or self.sport[0] not in (3,14)):raise ValueError('sport mode unavailable or not walking')
 def stop_feedback(self):
  return self.gates.get('armed',(True,0.)), self.odom, self.adapter

 def stopped_for_resume(self):
  return stopped_and_disarmed(time.monotonic(),*self.stop_feedback())

 def operator_resume(self,request,response):
  try:
   with self.lock:
    if not self.manual_wait or self.resume_event.is_set():raise ValueError('no paused task awaiting execution')
    if self.cancelled or time.monotonic()>=self.manual_deadline:raise ValueError('task cancelled or expired')
    self.healthy(allow_soft=True);self.check_owners();self.pose('map')
    if not self.stopped_for_resume():raise ValueError('robot must be stopped and disarmed')
    self.resume_event.set()
   response.success=True;response.message='operator resume accepted; checking fresh plan before motion'
  except Exception as e:response.success=False;response.message=str(e)
  return response

 def manual_pause(self,handle,deadline,reason):
  # The outer NavigateToPose action and waypoint remain alive. Only the inner
  # controller action is cancelled. No goal or enable is replayed on recovery.
  self.pause_pub.publish(Bool(data=True));self.session.publish(Bool(data=False));self.control.publish(Bool(data=False))
  self.resume_origin='operator';pause_started=time.monotonic();self.auto_budget.since=None
  self.resume_event.clear();stopped=None;stop_end=min(deadline,time.monotonic()+STOP_CONFIRM_TIMEOUT+1.)
  while True:
   self.paused_check_manual(handle,stop_end)
   if self.stopped_for_resume():
    if stopped is None:stopped=time.monotonic()
    if time.monotonic()-stopped>=.5:break
   else:stopped=None
   time.sleep(.02)
  self.manual_deadline=deadline
  with self.lock:self.manual_wait=True
  automatic=self.auto_enabled and self.auto_budget.eligible(reason)
  self.publish('auto_paused' if automatic else 'waiting_operator',reason,ready_for_resume=True,automatic_retries_remaining=self.auto_budget.maximum-self.auto_budget.used)
  try:
   while not self.resume_event.is_set():
    self.paused_check_manual(handle,deadline)
    if automatic:
     self.check_owners()
     healthy=True
     try:self.healthy(allow_soft=True);self.pose('map')
     except Exception:
      # Hard adapter/API faults are handled above. Missing readiness never
      # authorizes motion; keep waiting inside the original task deadline.
      healthy=False
     if self.auto_budget.ready(time.monotonic(),pause_started,reason,healthy,self.stopped_for_resume()):
      self.auto_budget.consume();self.resume_origin='automatic';self.resume_event.set()
    time.sleep(.05)
   self.healthy(allow_soft=True);self.check_owners();self.pose('map')
   if not self.stopped_for_resume():raise ValueError('resume stop check failed')
   if not self.adapter_ack.wait_for_service(timeout_sec=1.):raise ValueError('adapter acknowledge service unavailable')
   ack=self.wait(self.adapter_ack.call_async(Trigger.Request()),min(deadline,time.monotonic()+2.),handle)
   if not ack.success:raise ValueError('pause acknowledgement refused: '+ack.message)
   until=min(deadline,time.monotonic()+1.);reset_at=time.monotonic();self.reset.publish(Bool(data=True))
   while True:
    self.paused_check_manual(handle,until)
    adapter_ok=self.adapter is not None and self.adapter[1]>=reset_at and not self.adapter[0].get('stop')
    gate_ok=self.gate_status is not None and self.gate_status[1]>=reset_at and self.gate_status[0]['mode']=='idle'
    if adapter_ok and gate_ok:break
    time.sleep(.02)
  finally:
   with self.lock:self.manual_wait=False
   self.resume_event.clear()

 def paused_check_manual(self,handle,deadline):
  if self.cancelled or handle.is_cancel_requested:raise InterruptedError('cancelled')
  if time.monotonic()>=deadline:raise TimeoutError('operator pause deadline')
  if self.request_audit_error or self.api_error or self.external_control_seen:raise ValueError('control/API fault during pause')
  if self.adapter is not None and self.adapter[0].get('stop') and not is_soft_stop(self.adapter[0].get('state')):
   raise ValueError('hard adapter fault during pause: '+str(self.adapter[0].get('state')))

 def accept(self,request):
  try:
   if request.pose.header.frame_id!='map' or (request.behavior_tree and not is_intermediate(request.behavior_tree)):raise ValueError('map goal/default tree required')
   self.healthy();start=self.pose('map');v=request.pose.pose;q=v.orientation
   goal=pose_from_transform(v.position.x,v.position.y,q.x,q.y,q.z,q.w)
   validate_goal(start,goal,self.max_route);self.check_owners()
   if math.hypot(self.odom[0].twist.twist.linear.x,self.odom[0].twist.twist.linear.y)>.015:raise ValueError('not stationary')
   with self.lock:
    if self.used:raise ValueError('session active or fault-latched; do not queue goals')
    self.used=True;self.escape_used=False;self.cancelled=False;self.active=None;self.guard=None;self.api_error=None;self.request_ids.clear();self.motion_started=None
   return GoalResponse.ACCEPT
  except Exception as e:self.publish('rejected',str(e));return GoalResponse.REJECT
 def cancel(self,handle):
  self.cancelled=True;self.session.publish(Bool(data=False));self.control.publish(Bool(data=False))
  if self.active is not None:self.active.cancel_goal_async()
  return CancelResponse.ACCEPT
 def pose_goal(self,m):
  g=NavigateToPose.Goal();g.pose=m;self.self_client.send_goal_async(g)
 def clicked(self,m):
  try:
   if m.header.frame_id!='map':raise ValueError('clicked point must be map')
   current=self.pose('map');a=math.atan2(m.point.y-current[1],m.point.x-current[0]);g=NavigateToPose.Goal();g.pose=PoseStamped();g.pose.header=m.header;g.pose.pose.position=m.point;g.pose.pose.position.z=0.;g.pose.pose.orientation.z=math.sin(a/2);g.pose.pose.orientation.w=math.cos(a/2)
   self.self_client.send_goal_async(g)
  except Exception as e:self.publish('rejected',str(e))
 def wait(self,f,deadline,handle):
  while not f.done():
   if self.cancelled or handle.is_cancel_requested or time.monotonic()>deadline:
    # A server may accept after we leave this wait. Cancel that late handle;
    # never let an orphan goal continue behind a completed RViz task.
    def cancel_late(done):
     try:
      accepted=done.result()
      if getattr(accepted,'accepted',False):accepted.cancel_goal_async()
     except Exception:pass
    f.add_done_callback(cancel_late)
    if self.cancelled or handle.is_cancel_requested:raise InterruptedError('cancelled')
    raise TimeoutError('request deadline')
   time.sleep(.01)
  return f.result()
 def arm_session(self,handle,deadline):
  self.healthy();self.check_owners();started=time.monotonic();self.motion_started=started
  self.control.publish(Bool(data=True))
  while not self.gates.get('armed',(False,0))[0]:
   if time.monotonic()-started>1. or self.cancelled or handle.is_cancel_requested:raise ValueError('enable failed/cancelled')
   time.sleep(.01)
  while self.adapter is None or self.adapter[1]<started or self.adapter[0]['state']!='zero':
   if time.monotonic()-started>1. or self.cancelled:raise ValueError('fresh neutral handshake failed')
   self.healthy(armed=True);time.sleep(.01)
  self.session.publish(Bool(data=True))
  while not (self.gate_status and self.gate_status[1]>=started and self.gate_status[0]['mode']=='running'):
   self.paused_check(handle,min(deadline,started+1.),True);time.sleep(.01)
  return started

 def execute(self,handle):
  result=NavigateToPose.Result();success=False;reason='';started=None
  overall_deadline=time.monotonic()+self.max_seconds
  self.auto_budget=AutoResumeBudget()
  try:
   # Action availability alone does not mean lifecycle bringup/bonding succeeded.
   # Fail before arming if either manager is not fully active.
   for manager in ['/lifecycle_manager_navigation','/b2w_nav/internal/lifecycle_manager_navigator']:
    client=self.create_client(Trigger,manager+'/is_active',callback_group=self.group)
    try:
     if not client.wait_for_service(timeout_sec=2.):raise ValueError('lifecycle manager unavailable: '+manager)
     if not self.wait(client.call_async(Trigger.Request()),time.monotonic()+2.,handle).success:
      raise ValueError('lifecycle bringup incomplete: '+manager)
    finally:self.destroy_client(client)
   internal_request=NavigateToPose.Goal();internal_request.pose=handle.request.pose
   if is_intermediate(handle.request.behavior_tree):internal_request.behavior_tree=str(Path(__file__).resolve().parent/'navigate_transition.xml')
   self.publish('planning');self.healthy();start_map=self.pose('map');origin=self.pose('odom');v=handle.request.pose.pose;q=v.orientation;goal=pose_from_transform(v.position.x,v.position.y,q.x,q.y,q.z,q.w)
   if not self.planner.server_is_ready() or not self.navigator.server_is_ready():raise ValueError('navigation servers unavailable')
   # The robot may still be at the padding-overlap position from the last stop.
   # Only a fully checked bounded escape may arm before a full route exists.
   if self.escape_enabled:
    grid=self.fresh_escape_grid()
    if not grid.clear_pose(start_map):
     candidate=propose_escape(grid,start_map,True,False,exit_target=goal[:2])
     if candidate is not None:
      started=self.arm_session(handle,overall_deadline)
      self.pause_pub.publish(Bool(data=True));self.publish('paused','initial_padding_overlap')
      self.wait_paused_stop(handle,min(overall_deadline,time.monotonic()+3.))
      self.try_straight_escape(handle,min(overall_deadline,time.monotonic()+ESCAPE_TIMEOUT+3.))
   rr=self.checked_plan(handle,handle.request,overall_deadline,started is not None)
   points=[]
   for p in rr.result.path.poses:
    q=p.pose.orientation;points.append(pose_from_transform(p.pose.position.x,p.pose.position.y,q.x,q.y,q.z,q.w))
   length,seconds=path_budget(points,self.max_route,self.max_seconds)
   self.guard=RouteGuard(points,min(45.,length*1.5+3.));self.path_stamp=time.monotonic()
   if started is None:started=self.arm_session(handle,overall_deadline)
   deadline=min(overall_deadline,started+seconds)
   self.publish('running')
   while True:
    self.recovery_reason=None
    gh=self.wait(self.navigator.send_goal_async(internal_request,feedback_callback=lambda m:handle.publish_feedback(m.feedback)),deadline,handle)
    if not gh.accepted:raise ValueError('navigator rejected')
    self.active=gh;future=gh.get_result_async()
    # The old action is terminated before this new action is admitted.
    # Resume drops all commands cached before this message.
    self.pause_pub.publish(Bool(data=False))
    while not future.done():
     if handle.is_cancel_requested or self.cancelled:raise InterruptedError('cancelled')
     if time.monotonic()>=deadline:raise TimeoutError('session deadline')
     try:self.healthy(armed=True)
     except ValueError:
      # Disarm/status messages can cross in flight. Wait briefly for the cause,
      # never convert a missing/unknown cause into permission to resume.
      until=time.monotonic()+.15
      while time.monotonic()<until and not (self.adapter and self.adapter[0].get('stop')):time.sleep(.01)
      if not (self.adapter and time.monotonic()-self.adapter[1]<.25 and is_soft_stop(self.adapter[0].get('state'))):raise
      self.recovery_reason='adapter paused: '+self.adapter[0]['state']
     if self.recovery_reason:
      self.pause_pub.publish(Bool(data=True));gh.cancel_goal_async()
      break
     if time.monotonic()-self.path_stamp>2.5:raise ValueError('checked path updates stale')
     reason=self.guard.observe(self.pose('map'),self.pose('odom'),time.monotonic())
     if reason=='route_deviation':
      self.recovery_reason=reason;self.pause_pub.publish(Bool(data=True));gh.cancel_goal_async();break
     if reason!='ok':raise ValueError(reason)
     time.sleep(.01)
    if future.done() and future.result().status==4:break
    self.pause_pub.publish(Bool(data=True))
    until=time.monotonic()+.15
    while self.recovery_reason is None and time.monotonic()<until:time.sleep(.01)
    why=self.recovery_reason
    if not (recoverable(why) or (why and why.startswith('adapter paused: '))):
     # A controller abort such as Failed to make progress may be retried only
     # by the operator, with healthy sensors and no control/API fault.
     self.healthy(allow_soft=True);self.check_owners()
     why='navigator stopped; operator review required'
    self.pause_pub.publish(Bool(data=True));self.session.publish(Bool(data=False));self.control.publish(Bool(data=False))
    if not future.done():self.wait(future,min(deadline,time.monotonic()+2.),handle)
    self.active=None
    self.manual_pause(handle,deadline,why)
    self.publish('replanning',self.resume_origin+' continuation; checking path')
    resumed_armed=False
    if self.escape_enabled and self.resume_origin!='automatic' and why in ('exact-goal route fails padded footprint sweep','Local trajectory blocked'):
     self.arm_session(handle,deadline);resumed_armed=True
     self.pause_pub.publish(Bool(data=True));self.wait_paused_stop(handle,min(deadline,time.monotonic()+3.))
     self.try_straight_escape(handle,min(deadline,time.monotonic()+ESCAPE_TIMEOUT+3.))
    rr=self.checked_plan(handle,handle.request,deadline,resumed_armed)
    if self.resume_origin=='automatic':
     self.healthy();self.check_owners()
     if not resumed_armed and not self.stopped_for_resume():raise ValueError('automatic resume must remain stopped')
     rr=self.checked_plan(handle,handle.request,deadline,resumed_armed)
    self.path_stamp=time.monotonic();self.recovery_reason=None
    if not resumed_armed:self.arm_session(handle,deadline)
    self.publish('resuming',self.resume_origin+'; fresh_checked_path_after_stop')
   success=True;reason='waypoint_position_reached' if is_intermediate(handle.request.behavior_tree) else 'position_reached_once_then_heading'
  except Exception as e:reason=str(e)
  finally:
   with self.lock:self.manual_wait=False
   self.resume_event.clear()
   self.pause_pub.publish(Bool(data=True))
   self.session.publish(Bool(data=False));self.control.publish(Bool(data=False))
   if self.active is not None:self.active.cancel_goal_async()
   if success:
    if not confirm_goal_stop(time.monotonic(),self.stop_feedback):
     success=False;reason='post-stop stationary feedback unconfirmed'
   else:
    # Failed and cancelled actions retain their original shutdown interval.
    time.sleep(2.)
   error=None
   if started is not None and self.gates.get('armed',(True,0))[0]:success=False;reason='bridge disarm unconfirmed'
   if success:
    try:
     error=position_error(goal,self.pose('map'))
     # Both modes have already confirmed XY. Only the final goal also requires yaw.
     if not math.isfinite(error):success=False;reason='invalid post-stop position'
     tolerance=heading_tolerance(handle.request.behavior_tree)
     if tolerance is not None and abs(wrap(self.pose('map')[2]-goal[2]))>tolerance+1e-12:
      success=False;reason='post-stop heading outside tolerance'
     if self.odom is None or time.monotonic()-self.odom[1]>.25 or math.hypot(self.odom[0].twist.twist.linear.x,self.odom[0].twist.twist.linear.y)>.015:success=False;reason='post-stop stationary feedback unconfirmed'
    except Exception as e:success=False;reason=str(e)
   # A user cancellation may return to idle only after the same stop checks.
   can_reuse=False
   if not success and self.odom is not None and self.gate_status is not None:
    can_reuse=cancelled_session_reusable(reason,self.cancelled or handle.is_cancel_requested,
     self.gates.get('armed',(True,0))[0],math.hypot(self.odom[0].twist.twist.linear.x,self.odom[0].twist.twist.linear.y),
     time.monotonic()-self.odom[1],None if self.active is None else self.active.status,self.gate_status[0])
    if can_reuse:
     try:self.healthy();self.check_owners()
     except Exception:can_reuse=False
   if success or can_reuse:
    reset_at=time.monotonic();self.reset.publish(Bool(data=True))
    while time.monotonic()-reset_at<.6:
     if self.gate_status is not None and self.gate_status[1]>=reset_at and self.gate_status[0]['mode']=='idle':
      with self.lock:self.used=False
      break
     time.sleep(.01)
   self.guard=None
   self.publish('succeeded' if success else ('cancelled' if self.cancelled or handle.is_cancel_requested else 'failed'),reason,post_stop_error_m=error,acceptance_policy='position_only' if is_intermediate(handle.request.behavior_tree) else 'position_once_then_heading',ready_for_next_goal=not self.used)
   if handle.is_cancel_requested:handle.canceled()
   elif success:handle.succeed()
   else:handle.abort()
  return result

def main():
 rclpy.init();n=GoalSession();ex=MultiThreadedExecutor(num_threads=4);ex.add_node(n)
 try:ex.spin()
 except KeyboardInterrupt:pass
 finally:
  try:
   if rclpy.ok():n.cancel(None)
  except rclpy._rclpy_pybind11.RCLError:pass  # ROS may shut down between check and publish.
  ex.shutdown();n.destroy_node()
  if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
