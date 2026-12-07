"""Short-window yaw derivative for a bounded trial; does not modify production odometry."""
import math
from collections import deque
class YawRate:
 def __init__(self):self.samples=deque();self.last=None;self.unwrapped=0.
 def update(self,t,yaw):
  if not math.isfinite(t) or not math.isfinite(yaw):raise ValueError('nonfinite_yaw')
  if self.last is not None:
   last_t,last_yaw=self.last
   if t<=last_t:raise ValueError('nonincreasing_yaw_time')
   if t-last_t>.15:self.samples.clear()
   self.unwrapped+=math.atan2(math.sin(yaw-last_yaw),math.cos(yaw-last_yaw))
  self.last=(t,yaw);self.samples.append((t,self.unwrapped))
  while len(self.samples)>1 and t-self.samples[0][0]>.20+1e-9:self.samples.popleft()
  if len(self.samples)<4 or t-self.samples[0][0]<.10-1e-9:return None
  n=len(self.samples);base=self.samples[0][0]
  mt=sum(x-base for x,y in self.samples)/n;my=sum(y for x,y in self.samples)/n
  return sum((x-base-mt)*(y-my) for x,y in self.samples)/sum((x-base-mt)**2 for x,y in self.samples)
