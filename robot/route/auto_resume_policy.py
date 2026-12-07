"""Bounded automatic retry; never resets task or bridge time budgets."""
from manual_pause_policy import is_soft_stop
from recovery_policy import GEOMETRY_BLOCKED, recoverable
class AutoResumeBudget:
 def __init__(self,maximum=3,cooldown=5.,stable=2.):
  self.maximum=maximum;self.cooldown=cooldown;self.stable=stable;self.used=0;self.since=None
 def eligible(self,reason):
  return self.used<self.maximum and (recoverable(reason) or (reason.startswith('adapter paused: ') and is_soft_stop(reason.split(': ',1)[1])))
 def ready(self,now,pause_started,reason,healthy,stopped):
  if not self.eligible(reason) or not healthy or not stopped:self.since=None;return False
  if self.since is None:self.since=now
  first_obstruction = self.used == 0 and reason in GEOMETRY_BLOCKED
  return (first_obstruction or now-pause_started>=self.cooldown) and now-self.since>=self.stable
 def consume(self):
  if self.used>=self.maximum:raise ValueError('automatic resume budget exhausted')
  self.used+=1;self.since=None
