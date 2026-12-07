"""Short straight escape from padding overlap, never from a body collision.

Reverse geometry can be evaluated with rear evidence. Hardware executor remains
forward-only because the current front-180 scan and actuator model cannot certify
reverse motion. All distances are metres, rates use monotonic seconds.
"""
import math
import numpy as np
from route_geometry import Grid, wrap
MAX_DISTANCE=.40
ESCAPE_TIMEOUT=18.
STOP_RESERVE=.08
BODY_LENGTH=1.098
BODY_WIDTH=.55
STEP=.01

def hard_grid(g):
 # The physical body is distinct from the recoverable navigation padding.
 # Generic Grid guards bound sampled turning; straight sweeps are exact below.
 body=Grid(g.data,g.res,g.origin,length=BODY_LENGTH,width=BODY_WIDTH,padding=0.)
 body.guard=0.;body.hl=BODY_LENGTH/2;body.hw=BODY_WIDTH/2
 return body

def body_sweep_clear(g,start,distance):
 """Exact union of a constant-heading body translated along its own x axis."""
 if not all(math.isfinite(v) for v in (*start,distance)):return False
 body=hard_grid(g);body.hl+=abs(distance)/2
 return body.clear_pose(along(start,distance/2))

def overlap(g,pose):
 """Overlap area and occupied cell ids for the padded oriented rectangle."""
 x,y,a=pose;c,s=math.cos(a),math.sin(a);h=g.res/2
 ex=g.hl*abs(c)+g.hw*abs(s);ey=g.hl*abs(s)+g.hw*abs(c)
 lo=np.floor((np.array([x-ex,y-ey])-g.origin)/g.res).astype(int)
 hi=np.floor((np.array([x+ex,y+ey])-g.origin)/g.res).astype(int)
 if np.any(lo<0) or hi[0]>=g.data.shape[1] or hi[1]>=g.data.shape[0]:return math.inf,set(),True
 yy,xx=np.nonzero((g.data[lo[1]:hi[1]+1,lo[0]:hi[0]+1]<0)|(g.data[lo[1]:hi[1]+1,lo[0]:hi[0]+1]>=100))
 area=0.;cells=set();unknown=False
 for j,i in zip(yy+lo[1],xx+lo[0]):
  bx,by=g.origin+(np.array([i,j])+.5)*g.res
  pts=[]
  for dx,dy in [(-h,-h),(h,-h),(h,h),(-h,h)]:
   dx+=bx-x;dy+=by-y;pts.append([dx*c+dy*s,-dx*s+dy*c])
  for axis,bound,sign in [(0,g.hl,1),(0,g.hl,-1),(1,g.hw,1),(1,g.hw,-1)]:
   clipped=[]
   for u,v in zip(pts,pts[1:]+pts[:1]):
    du=sign*u[axis]-bound;dv=sign*v[axis]-bound
    if du<=0:clipped.append(u)
    if (du<=0)!=(dv<=0):
     k=du/(du-dv);clipped.append([u[0]+k*(v[0]-u[0]),u[1]+k*(v[1]-u[1])])
   pts=clipped
   if not pts:break
  ar=abs(sum(u[0]*v[1]-u[1]*v[0] for u,v in zip(pts,pts[1:]+pts[:1])))/2 if pts else 0.
  if ar>1e-12:area+=ar;cells.add((int(i),int(j)));unknown|=g.data[j,i]<0
 return area,cells,bool(unknown)

def along(p,d):return [p[0]+d*math.cos(p[2]),p[1]+d*math.sin(p[2]),p[2]]

def safe_segment(g,start,distance,initial_cells=None,initial_area=None):
 """Exact body swept volume; soft padding must withdraw without new contacts."""
 if not body_sweep_clear(g,start,distance):return False
 area,cells,unknown=overlap(g,start)
 if unknown or not math.isfinite(area):return False
 initial_cells=cells if initial_cells is None else initial_cells
 if not cells<=initial_cells:return False
 if initial_area is not None and area>initial_area+1e-8:return False
 previous=area
 for d in np.linspace(0.,distance,max(1,math.ceil(abs(distance)/STEP))+1):
  p=along(start,float(d))
  score,hit,unk=overlap(g,p)
  if unk or not hit<=initial_cells or score>previous+1e-8:return False
  previous=score
 return True

def propose_escape(g,start,front_observed=False,rear_observed=False,exit_target=None,max_distance=MAX_DISTANCE):
 if not math.isfinite(max_distance) or not 0<=max_distance<=MAX_DISTANCE:return None
 if not all(math.isfinite(v) for v in start) or g.clear_pose(start):return None
 area,cells,unknown=overlap(g,start)
 if unknown or area<=0 or not math.isfinite(area) or not hard_grid(g).clear_pose(start):return None
 for direction,observed in [(1,front_observed),(-1,rear_observed)]:
  if not observed:continue
  for d in np.arange(.05,max_distance+1e-8,.01):
   end=along(start,direction*float(d))
   if not g.clear_pose(end):continue
   if exit_target is not None:
    # Leave room for the following path alignment, including small heading noise.
    heading=math.atan2(exit_target[1]-end[1],exit_target[0]-end[0])
    reserved=Grid(g.data,g.res,g.origin,length=1.098,width=.55,padding=.18)
    if not reserved.sweep([end,[end[0],end[1],heading]]):continue
   if safe_segment(g,start,direction*(float(d)+STOP_RESERVE),cells,area):
    return {'direction':direction,'distance':float(d),'start':list(start),'end':end,'initial_area':area,'initial_cells':[list(p) for p in cells]}
 return None

def valid_remaining(g,pose,plan):
 dx=pose[0]-plan['start'][0];dy=pose[1]-plan['start'][1];a=plan['start'][2]
 progress=plan['direction']*(dx*math.cos(a)+dy*math.sin(a))
 remaining=max(0.,plan['distance']-progress)+STOP_RESERVE
 return safe_segment(g,pose,plan['direction']*remaining,set(map(tuple,plan['initial_cells'])),plan['initial_area'])

class EscapeProgress:
 def __init__(self,odom,plan,now):self.origin=odom;self.plan=plan;self.started=now;self.last=now;self.best=0.;self.progress_at=now
 def update(self,odom,now):
  if not all(math.isfinite(v) for v in (*odom,now)) or now<self.last:return 'invalid_escape_feedback'
  self.last=now
  if now-self.started>=ESCAPE_TIMEOUT:return 'escape_deadline'
  dx=odom[0]-self.origin[0];dy=odom[1]-self.origin[1];a=self.origin[2]
  forward=self.plan['direction']*(dx*math.cos(a)+dy*math.sin(a));lateral=-dx*math.sin(a)+dy*math.cos(a)
  if abs(wrap(odom[2]-a))>math.radians(4):return 'heading_drift'
  if abs(lateral)>.04:return 'lateral_drift'
  if forward<-.025:return 'wrong_direction'
  if forward>self.plan['distance']+STOP_RESERVE:return 'escape_overshoot'
  if forward>=self.plan['distance']:return 'complete'
  if forward>self.best+.005:self.best=forward;self.progress_at=now
  if now-self.progress_at>3.:return 'escape_no_progress'
  return 'moving'


class EscapeBudget:
 """One episode, including stopped replans; no distance/time renewal."""
 def __init__(self,odom,now):
  self.origin=tuple(odom);self.last=tuple(odom);self.started=now;self.last_time=now
  self.travel=0.;self.attempts=0
 @property
 def remaining(self):return max(0.,MAX_DISTANCE-self.travel)
 def observe(self,odom,now):
  if not all(math.isfinite(v) for v in (*odom,now)) or now<self.last_time:raise ValueError('invalid_escape_feedback')
  a=self.origin[2];dx=odom[0]-self.origin[0];dy=odom[1]-self.origin[1]
  if abs(wrap(odom[2]-a))>math.radians(4):raise ValueError('escape_episode_heading_drift')
  if abs(-dx*math.sin(a)+dy*math.cos(a))>.04:raise ValueError('escape_episode_lateral_drift')
  if dx*math.cos(a)+dy*math.sin(a)<-.025:raise ValueError('escape_episode_wrong_direction')
  self.travel+=math.dist(odom[:2],self.last[:2]);self.last=tuple(odom);self.last_time=now
  if self.travel>MAX_DISTANCE+STOP_RESERVE:raise ValueError('escape_episode_overshoot')
 def begin(self,distance,now):
  if not math.isfinite(distance) or not math.isfinite(now) or now<self.last_time:return False
  if self.attempts>=3 or now-self.started>=ESCAPE_TIMEOUT or not 0<distance<=self.remaining+1e-9:return False
  self.attempts+=1;return True
