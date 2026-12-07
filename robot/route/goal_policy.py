"""Position acceptance in map coordinates, including after stopping."""
import math
import time
POSITION_TOLERANCE_M=.03

def position_error(goal,pose):
 if not all(math.isfinite(v) for v in (*goal[:2],*pose[:2])):return math.inf
 return math.hypot(pose[0]-goal[0],pose[1]-goal[1])

def within_goal(goal,pose):
 return position_error(goal,pose)<=POSITION_TOLERANCE_M

def missed_goal_plane(start,goal,pose):
 """Stop a straight-only trial once it passes the goal outside acceptance.

 This is a failure stop, never a successful arrival or steering correction.
 """
 if not all(math.isfinite(v) for v in (*start[:2],*goal[:2],*pose[:2])):
  raise ValueError('Nonfinite goal-plane geometry')
 dx,dy=goal[0]-start[0],goal[1]-start[1]
 length2=dx*dx+dy*dy
 if length2<1e-12:raise ValueError('Zero-length goal')
 projection=(pose[0]-start[0])*dx+(pose[1]-start[1])*dy
 return projection>=length2 and not within_goal(goal,pose)

def stopped_and_disarmed(now, armed_status, odom, adapter):
 armed, stamp = armed_status
 if armed or now-stamp>.25 or not odom or now-odom[1]>.25 or not adapter or now-adapter[1]>.25:
  return False
 v=odom[0].twist.twist.linear
 return math.hypot(v.x,v.y)<=.015 and abs(adapter[0].get('measured_yaw_rate',math.inf))<=.03

def confirm_goal_stop(requested_at, feedback):
 """Require new disarm, neutral output and continuous stationary feedback after release."""
 since=None
 while time.monotonic()-requested_at<2.:
  now=time.monotonic()
  armed,odom,adapter=feedback()
  if (stopped_and_disarmed(now,armed,odom,adapter)
      and min(armed[1],odom[1],adapter[1])>=requested_at
      and adapter[0].get('stop') is False
      and adapter[0].get('actuator_input')==0. and adapter[0].get('angular_input')==0.):
   if since is None:since=now
   if now-since>=.5:return True
  else:since=None
  time.sleep(.02)
 return False
