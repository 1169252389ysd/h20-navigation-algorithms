"""Diagnostic 2D scan/map seed matching. Pure numerical code; no ROS publishers."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt,map_coordinates

def wrap(a):return math.atan2(math.sin(a),math.cos(a))

def scan_points(ranges, angle_min, increment, extrinsic):
    r=np.asarray(ranges,dtype=float);a=angle_min+np.arange(len(r))*increment
    good=np.isfinite(r)&(r>=.5)&(r<18.)
    if good.sum()<60:raise ValueError('有效扫描点不足60个')
    x,y,yaw=extrinsic;a=a[good]+yaw
    return np.column_stack((x+r[good]*np.cos(a),y+r[good]*np.sin(a)))[::2]

class Matcher:
    def __init__(self, grid, resolution, origin):
        self.grid=np.asarray(grid);self.res=float(resolution);self.origin=np.array(origin[:2]);self.h,self.w=self.grid.shape
        if len(origin)>2 and abs(origin[2])>1e-6:raise ValueError('暂不支持旋转栅格原点，需手动定位')
        if not (self.grid>=65).any():raise ValueError('地图没有障碍')
        self.free=(self.grid>=0)&(self.grid<25)
        self.distance=distance_transform_edt(self.grid<65)*self.res

    def score(self, points, positions, yaw):
        c,s=np.cos(yaw),np.sin(yaw);rot=points@np.array([[c,s],[-s,c]])
        xy=positions[:,None,:]+rot[None,:,:];cells=(xy-self.origin)/self.res-.5
        dist=map_coordinates(self.distance,[cells[:,:,1],cells[:,:,0]],order=1,mode='constant',cval=1.2)
        base=np.floor((positions-self.origin)/self.res).astype(int)
        inside=(base[:,0]>=0)&(base[:,0]<self.w)&(base[:,1]>=0)&(base[:,1]<self.h)
        allowed=np.zeros(len(base),bool);allowed[inside]=self.free[base[inside,1],base[inside,0]]
        values=np.minimum(dist,1.2).mean(axis=1);values[~allowed]=10.
        return values,dist

    def refine(self, points, seed, radius=.3, yaw_radius=5):
        _,x,y,yaw=seed;pos=np.stack(np.meshgrid(np.arange(x-radius,x+radius+.001,.05),np.arange(y-radius,y+radius+.001,.05)),axis=-1).reshape(-1,2)
        best=None
        for a in np.arange(yaw-math.radians(yaw_radius),yaw+math.radians(yaw_radius+.01),math.radians(1)):
            scores,d=self.score(points,pos,a);i=int(np.argmin(scores))
            row={'score':float(scores[i]),'x':float(pos[i,0]),'y':float(pos[i,1]),'yaw':wrap(float(a)),'hit_fraction':float(np.mean(d[i]<.30))}
            if best is None or row['score']<best['score']:best=row
        return best

    def search(self, points, cancelled=None):
        pos=np.stack(np.meshgrid(np.arange(self.origin[0]+self.res,self.origin[0]+self.w*self.res,.45),np.arange(self.origin[1]+self.res,self.origin[1]+self.h*self.res,.45)),axis=-1).reshape(-1,2)
        cells=np.floor((pos-self.origin)/self.res).astype(int);pos=pos[self.free[cells[:,1],cells[:,0]]]
        if not len(pos):raise ValueError('没有可定位的空闲栅格')
        coarse=[]
        for yaw in np.deg2rad(np.arange(-180,180,5)):
            # Bound temporary arrays for large maps.
            for begin in range(0,len(pos),1500):
                if cancelled is not None and cancelled.is_set():
                    raise InterruptedError('扫描匹配已取消')
                chunk=pos[begin:begin+1500];values,_=self.score(points,chunk,yaw)
                for i in np.argsort(values)[:5]:coarse.append((float(values[i]),*chunk[i],float(yaw)))
        distinct=[]
        for item in sorted(coarse):
            if all(math.hypot(item[1]-q[1],item[2]-q[2])>.75 or abs(wrap(item[3]-q[3]))>math.radians(25) for q in distinct):distinct.append(item)
            if len(distinct)==5:break
        refined=[]
        for v in distinct:
            if cancelled is not None and cancelled.is_set():
                raise InterruptedError('扫描匹配已取消')
            refined.append(self.refine(points,v))
        refined.sort(key=lambda v:v['score'])
        return {'best':refined[0],'candidates':refined,'beams':len(points)}

def confident(result):
    b=result['best']
    if b['score']>.18 or b['hit_fraction']<.85:return False,'扫描与地图贴合不足'
    alternatives=[c for c in result['candidates'][1:] if math.hypot(c['x']-b['x'],c['y']-b['y'])>.4 or abs(wrap(c['yaw']-b['yaw']))>math.radians(15)]
    if alternatives and min(c['score'] for c in alternatives)-b['score']<.04:return False,'地图中有多个相似位置，需手动指定'
    return True,'匹配质量及候选差距通过'

def stable_pose(before,after):
    return math.hypot(after[0]-before[0],after[1]-before[1])<.04 and abs(wrap(after[2]-before[2]))<math.radians(3)
