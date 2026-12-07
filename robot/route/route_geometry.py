"""Exact goal anchoring; global centerline and local footprint responsibilities.

Unknown/out-of-bounds cells block. Published costmap 100 is lethal; inflated
costs are not physical obstacles. Body + padding is tested explicitly instead.
The extra interpolation margin bounds translation/rotation between samples.
"""
import math
import numpy as np

def wrap(a):return math.atan2(math.sin(a),math.cos(a))

def pose_from_transform(x,y,qx,qy,qz,qw):
 values=(x,y,qx,qy,qz,qw)
 if not all(math.isfinite(v) for v in values):raise ValueError('nonfinite transform')
 norm=qx*qx+qy*qy+qz*qz+qw*qw
 if abs(norm-1.)>.01:raise ValueError('invalid quaternion')
 return x,y,math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))

class Grid:
 def __init__(self,data,resolution,origin,origin_yaw=0.,length=1.098,width=.55,padding=.10):
  if not all(math.isfinite(v) for v in (resolution,*origin,origin_yaw,length,width,padding)) or resolution<=0 or length<=0 or width<=0 or padding<0 or abs(origin_yaw)>1e-8:
   raise ValueError('unsupported grid geometry')
  self.data=np.asarray(data);self.res=resolution;self.origin=np.array(origin)
  if self.data.ndim!=2 or not self.data.size:raise ValueError('empty grid')
  if np.any((self.data < -1)|(self.data>100)):raise ValueError('invalid costmap values')
  self.step=min(.025,resolution/4)
  radius=math.hypot(length/2+padding,width/2+padding)
  self.guard=self.step/2+radius*math.radians(1)
  self.hl=length/2+padding+self.guard;self.hw=width/2+padding+self.guard

 def clear_pose(self,pose):
  if not all(math.isfinite(v) for v in pose):return False
  x,y,a=pose;c,s=math.cos(a),math.sin(a);h=self.res/2
  ex=self.hl*abs(c)+self.hw*abs(s);ey=self.hl*abs(s)+self.hw*abs(c)
  low=np.floor((np.array([x-ex,y-ey])-self.origin)/self.res).astype(int)
  high=np.floor((np.array([x+ex,y+ey])-self.origin)/self.res).astype(int)
  height,width=self.data.shape
  if low[0]<0 or low[1]<0 or high[0]>=width or high[1]>=height:return False
  yy,xx=np.nonzero((self.data[low[1]:high[1]+1,low[0]:high[0]+1]<0)|(self.data[low[1]:high[1]+1,low[0]:high[0]+1]>=100))
  if not len(xx):return True
  d=self.origin+(np.column_stack((xx+low[0],yy+low[1]))+.5)*self.res-[x,y]
  cell_projection=h*(abs(c)+abs(s))
  overlap=(np.abs(d[:,0])<=ex+h)&(np.abs(d[:,1])<=ey+h)&(np.abs(d[:,0]*c+d[:,1]*s)<=self.hl+cell_projection)&(np.abs(-d[:,0]*s+d[:,1]*c)<=self.hw+cell_projection)
  return not bool(np.any(overlap))

 def sweep(self,poses):
  if not poses:return False
  if not self.clear_pose(poses[-1]):return False
  for p,q in zip(poses,poses[1:]):
   da=wrap(q[2]-p[2]);distance=math.hypot(q[0]-p[0],q[1]-p[1])
   count=max(1,math.ceil(distance/self.step),math.ceil(abs(da)/math.radians(2)))
   for i in range(count):
    u=i/count
    if not self.clear_pose((p[0]+u*(q[0]-p[0]),p[1]+u*(q[1]-p[1]),p[2]+u*da)):return False
  return True

 def clear_centerline(self,poses):
  # Global reference only: never declare whole-body clearance here.
  # Sample within quarter-cell; include neighbouring cells at grid boundaries.
  for p in densify(poses,self.res/4):
   xy=(np.array(p[:2])-self.origin)/self.res
   for dx in (-1e-7,1e-7):
    for dy in (-1e-7,1e-7):
     ix,iy=np.floor(xy+[dx,dy]).astype(int)
     if ix<0 or iy<0 or iy>=self.data.shape[0] or ix>=self.data.shape[1]:return False
     if self.data[iy,ix]<0 or self.data[iy,ix]>=100:return False
  return True

def with_tangents(points,start,goal):
 poses=[list(start)]
 for p,q in zip(points,points[1:]):
  if math.dist(p,q)>1e-8:poses.append([p[0],p[1],math.atan2(q[1]-p[1],q[0]-p[0])])
 poses.append([goal[0],goal[1],poses[-1][2]])
 poses.append(list(goal))
 return poses

def densify(poses,step=.025):
 out=[]
 for p,q in zip(poses,poses[1:]):
  count=max(1,math.ceil(math.dist(p[:2],q[:2])/step))
  for i in range(count):
   u=i/count;out.append([p[0]+u*(q[0]-p[0]),p[1]+u*(q[1]-p[1]),p[2]+u*wrap(q[2]-p[2])])
 out.append(list(poses[-1]));return out

def simplify_points(points,tolerance):
 # Remove sub-cell endpoint kinks. Every candidate is still swept with the body;
 # this is not permission to cut across occupied space or tighten padding.
 if len(points)<=2:return points
 a=np.array(points[0]);b=np.array(points[-1]);v=b-a;vv=float(v@v)
 inner=np.asarray(points[1:-1]);u=np.zeros(len(inner)) if vv<1e-12 else np.clip((inner-a)@v/vv,0,1)
 distances=np.linalg.norm(inner-(a+u[:,None]*v),axis=1)
 index=int(np.argmax(distances))+1
 if distances[index-1]<=tolerance:return [points[0],points[-1]]
 return simplify_points(points[:index+1],tolerance)[:-1]+simplify_points(points[index:],tolerance)

def condition_path(raw,start,goal,grid,transition=False):
 if len(raw)<1 or not all(math.isfinite(v) for p in [*raw,start,goal] for v in p):raise ValueError('invalid path')
 # Preserve Smac's clearance preference; do not replace it with a straight shortcut.
 anchored=[list(start[:2])]+[list(p[:2]) for p in raw[1:-1]]+[list(goal[:2])]
 poses=with_tangents(anchored,start,goal)
 if not grid.sweep(poses[:-1] if transition else poses):
  for tolerance in (.025,.05,.10):
   candidate=with_tangents(simplify_points(anchored,tolerance),start,goal)
   if grid.sweep(candidate[:-1] if transition else candidate):poses=candidate;break
  else:raise ValueError('smac footprint sweep blocked')
 return {'kind':'smac_2d_body_checked','poses':densify(poses[:-1] if transition else poses),'guard_m':grid.guard,'collision_authority':'global_and_local_footprint'}

def condition_lattice_path(raw,start,goal,grid):
 # Lattice yaw and zero-translation rotations are part of the motion plan.
 # Never replace them with tangents or smooth across a rotation primitive.
 if not raw or any(len(p)!=3 for p in raw) or not all(math.isfinite(v) for p in [*raw,start,goal] for v in p):raise ValueError('invalid lattice path')
 poses=[list(start)]+[list(p) for p in raw]+[list(goal)]
 if not grid.sweep(poses):raise ValueError('lattice footprint sweep blocked')
 out=[]
 for p,q in zip(poses,poses[1:]):
  da=wrap(q[2]-p[2]);n=max(1,math.ceil(math.dist(p[:2],q[:2])/.025),math.ceil(abs(da)/math.radians(2)))
  for j in range(n):out.append([p[0]+j/n*(q[0]-p[0]),p[1]+j/n*(q[1]-p[1]),wrap(p[2]+j/n*da)])
 out.append(list(goal))
 return {'kind':'lattice_se2','poses':out,'guard_m':grid.guard,'collision_authority':'global_and_local_footprint'}
