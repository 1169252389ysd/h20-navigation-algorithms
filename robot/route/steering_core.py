"""Experimental combined forward PI and bounded yaw feedback.

Mixed translation/rotation and low-rate yaw tracking are NOT field validated.
Angular feedback must be derived from pose, never the known zero yaw_speed.
"""
from dataclasses import dataclass, asdict
import math
from speed_adapter_core import SpeedAdapter, Output
from motion_limits import BODY_YAW_MAX_RADPS, API_YAW_MAX, API_IN_PLACE_YAW_MAX

@dataclass(frozen=True)
class SteeringOutput(Output):
 angular_input: float = 0.
 desired_yaw_rate: float = 0.
 measured_yaw_rate: float = 0.
 yaw_integral: float = 0.

class SteeringAdapter(SpeedAdapter):
 MAX_YAW_TARGET=BODY_YAW_MAX_RADPS
 MAX_YAW_INPUT=API_YAW_MAX
 MAX_ROTATION_INPUT=API_IN_PLACE_YAW_MAX
 YAW_BUILD_RATE=.5
 YAW_RELEASE_RATE=3.

 def __init__(self):
  super().__init__()
  self.reset_yaw()
  self.yaw_fast_since=None

 def reset_yaw(self):
  self.yaw_integral=0.
  self.yaw_input=0.
  self.yaw_target=0.
  self.yaw_tick=None
  self.previous_yaw_target=0.
  self.yaw_slow_since=None

 def reset_integral(self):
  super().reset_integral()
  self.reset_yaw()

 def command(self,vx,vy,wz,now):
  if not math.isfinite(wz) or abs(wz)>self.MAX_YAW_TARGET+1e-9:
   self.fail('unsupported_steering_command');return
  if abs(wz)<=1e-6:wz=0.
  # Forward zero clears only forward PI while an explicit turn is requested.
  saved=(self.yaw_integral,self.yaw_input,self.yaw_tick,self.previous_yaw_target,self.yaw_slow_since)
  super().command(vx,vy,0.,now)
  if vx==0. and wz!=0. and self.cmd is not None and not self.fault:
   self.yaw_integral,self.yaw_input,self.yaw_tick,self.previous_yaw_target,self.yaw_slow_since=saved
  if self.cmd is not None and self.cmd[1]==now and not self.fault:
   self.yaw_target=wz
   if wz==0.:self.reset_yaw()

 def feedback(self,vx,vy,wz,stamp,ros_now,now):
  super().feedback(vx,vy,wz,stamp,ros_now,now)
  if self.armed() and math.isfinite(wz) and abs(wz)>.5:
   if self.yaw_fast_since is None:self.yaw_fast_since=now
   if now-self.yaw_fast_since>=.20:self.fail('yaw_overspeed')
  else:self.yaw_fast_since=None

 def tick(self,now,ros_now):
  base=super().tick(now,ros_now)
  actual=self.odom[2] if self.odom else 0.
  if base.stop or base.state not in ('tracking','saturated','zero'):
   self.reset_yaw()
   return SteeringOutput(**asdict(base),measured_yaw_rate=actual)
  desired=self.yaw_target
  # Extra assistance is confined to commanded zero-translation turns.
  # Restore the mixed-motion limit immediately, including across mode changes.
  cap=self.MAX_ROTATION_INPUT if base.desired_body_velocity==0. else self.MAX_YAW_INPUT
  self.yaw_input=max(-cap,min(cap,self.yaw_input))
  if desired==0.:
   self.reset_yaw()
   return SteeringOutput(**asdict(base),measured_yaw_rate=actual)
  dt=.05 if self.yaw_tick is None else max(0.,min(.1,now-self.yaw_tick))
  self.yaw_tick=now
  if desired*self.previous_yaw_target<0.:
   self.yaw_integral=0.;self.yaw_input=0.
  else:
   direction=math.copysign(1.,desired)
   target=abs(desired)
   rate=direction*actual
   error=target-rate
   integral=direction*self.yaw_integral
   # Starting assistance is no longer needed once measured speed reaches target.
   # Remove that stored push in both turn directions, retaining negative trim.
   if rate>=target:integral=min(0.,integral)
   ff=3.*target
   p=.5*error
   unsat=ff+p+integral
   delta=max(-1.5,min(.10,8.*error))*dt
   if not ((unsat>=cap and delta>0) or (unsat<=0. and delta<0)):
    integral=max(-cap,min(cap,integral+delta))
   self.yaw_integral=direction*integral
   magnitude=max(0.,min(cap,ff+p+integral))
   # Also withdraw feedforward during overshoot; merely clearing integral leaves
   # the old 3x starting estimate pushing. Never issue opposite-direction torque.
   if rate>target+.02:
    magnitude=min(magnitude,ff*max(0.,(2.*target-rate)/target))
   current=max(0.,direction*self.yaw_input)
   step_rate=self.YAW_RELEASE_RATE if magnitude<current else self.YAW_BUILD_RATE
   current+=max(-step_rate*dt,min(step_rate*dt,magnitude-current))
   self.yaw_input=direction*current
  self.previous_yaw_target=desired
  if abs(self.yaw_input)>=cap-.01 and abs(actual)<.01:
   if self.yaw_slow_since is None:self.yaw_slow_since=now
   if now-self.yaw_slow_since>=3.:
    self.fail('yaw_no_progress')
    return SteeringOutput(actuator_input=0.,state=self.fault,stop=True,
                          desired_body_velocity=base.desired_body_velocity,
                          raw_vx=base.raw_vx,measured_yaw_rate=actual)
  else:self.yaw_slow_since=None
  return SteeringOutput(**asdict(base),angular_input=self.yaw_input,
                        desired_yaw_rate=desired,measured_yaw_rate=actual,
                        yaw_integral=self.yaw_integral)
