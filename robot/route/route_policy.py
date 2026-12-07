"""Finite route budgets and route-relative deviation checks, independent of ROS."""
import math, json
from motion_limits import API_FORWARD_MAX, API_YAW_MAX, API_IN_PLACE_YAW_MAX

def validate_request_owners(endpoints,mode,allowed_gids,optional_gids=()):
 # Keep exactly one ROS command bridge in real mode; pin native DDS by GID.
 if mode=='real':
  bridges=[v for v in endpoints if v.node_name=='cmd_vel_to_sport_mode' and v.node_namespace=='/']
  if len(bridges)!=1:raise ValueError('missing or multiple real bridges')
  endpoints=[v for v in endpoints if v is not bridges[0]]
 elif mode!='isolated':raise ValueError('invalid owner check mode')
 if not isinstance(allowed_gids,list) or any(not isinstance(g,list) or len(g)!=24 or any(type(v)!=int or not 0<=v<=255 for v in g) for g in allowed_gids):raise ValueError('invalid DDS baseline')
 approved={tuple(g) for g in allowed_gids}
 actual=set()
 for v in endpoints:
  if v.node_name!='_CREATED_BY_BARE_DDS_APP_' or v.node_namespace!='_CREATED_BY_BARE_DDS_APP_':raise ValueError('unexpected ROS publisher on real API')
  actual.add(tuple(v.endpoint_gid))
 if len(actual)!=len(endpoints) or len(approved)!=len(allowed_gids):
  raise ValueError('duplicate DDS endpoint ID')
 missing={bytes(g).hex() for g in approved-actual}
 added={bytes(g).hex() for g in actual-approved}
 required_missing=missing-set(optional_gids) if mode=='real' else missing
 if required_missing or added or (mode=='real' and not actual):
  raise ValueError(f'real API DDS baseline changed (missing={sorted(missing)}, added={sorted(added)})')

class RequestAudit:
 """Message-level conflict detection; request sequence is not sender authentication."""
 def __init__(self):self.previous=None
 def observe(self,api,rid,parameter,permitted):
  if api==1034:
   if json.loads(parameter)!=['bodyHeight','footRaiseHeight','speedLevel']:raise ValueError('unexpected state query')
   return
  if not permitted:raise ValueError('control traffic before approved enable')
  if api not in (1008,1003):raise ValueError('unexpected control API')
  if self.previous is not None and rid!=self.previous+1:raise ValueError('control request sequence changed')
  if api==1008:
   v=json.loads(parameter)
   if not isinstance(v,dict) or set(v)!={'x','y','z'} or not all(type(z) in (int,float) and math.isfinite(z) for z in v.values()):raise ValueError('invalid MOVE')
   yaw_cap=(API_IN_PLACE_YAW_MAX if v['x']==0. else API_YAW_MAX)+1e-6
   if not 0<=v['x']<=API_FORWARD_MAX+1e-6 or abs(v['y'])>.000001 or abs(v['z'])>yaw_cap:raise ValueError('MOVE outside reviewed limits')
   if self.previous is None and any(abs(z)>1e-9 for z in v.values()):raise ValueError('first MOVE must be neutral')
  elif self.previous is None:raise ValueError('STOP before neutral enable')
  self.previous=rid

def validate_goal(start,goal,max_distance=35.):
 if len(start)!=3 or len(goal)!=3 or not all(math.isfinite(x) for x in (*start,*goal)):
  raise ValueError('invalid goal pose')
 if not .1<=math.dist(start[:2],goal[:2])<=max_distance:
  raise ValueError('goal distance outside configured route budget')

def path_budget(path,max_length=35.,max_seconds=900.):
 if len(path)<2 or not all(len(p)==3 and all(math.isfinite(x) for x in p) for p in path):raise ValueError('invalid route')
 length=sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
 # Remaining paths may be arbitrarily short while the goal checker finishes
 # position/heading convergence. New goals retain validate_goal's 0.1m minimum.
 if not 0.<=length<=max_length:raise ValueError('route length outside configured budget')
 rotation=sum(abs(math.atan2(math.sin(b[2]-a[2]),math.cos(b[2]-a[2]))) for a,b in zip(path,path[1:]))
 # Include deliberate initial/final rotation, not just translational distance.
 return length,min(max_seconds,max(90.,length/.04+rotation/.04+40.))

class RouteGuard:
 def __init__(self,path,max_travel):
  self.set_path(path);self.max_travel=max_travel;self.travel=0.;self.last=None;self.off_since=None
 def set_path(self,path):
  if len(path)<2 or not all(len(p)==3 and all(math.isfinite(x) for x in p) for p in path):raise ValueError('invalid checked route')
  self.path=tuple(tuple(p) for p in path)
 def observe(self,map_pose,odom_pose,now):
  if not all(math.isfinite(v) for v in (*map_pose,*odom_pose,now)):return 'invalid_pose'
  if self.last is not None:self.travel+=math.dist(odom_pose[:2],self.last[:2])
  self.last=tuple(odom_pose)
  if self.travel>self.max_travel:return 'travel_budget'
  x,y=map_pose[:2];distance=math.inf
  for a,b in zip(self.path,self.path[1:]):
   dx,dy=b[0]-a[0],b[1]-a[1];ll=dx*dx+dy*dy
   u=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/ll)) if ll>1e-12 else 0.
   distance=min(distance,math.hypot(x-a[0]-u*dx,y-a[1]-u*dy))
  # Local detours may leave the reference by up to 1m inside the 6m local map.
  if distance>1.0:
   if self.off_since is None:self.off_since=now
   if now-self.off_since>=.4:return 'route_deviation'
  else:self.off_since=None
  return 'ok'
