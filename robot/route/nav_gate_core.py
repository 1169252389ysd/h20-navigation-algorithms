"""One bounded forward/steering navigation session. No controller velocity rescaling here."""
import math
from motion_limits import CRUISE_MAX_MPS, BODY_YAW_MAX_RADPS

class NavigationGate:
    TIMEOUT = 0.25
    DEADLINE = 900.0

    def __init__(self, allow_yaw=False):
        self.allow_yaw=allow_yaw
        self.desired_yaw=0.
        self.gates = {}
        self.mode = 'idle'
        self.reason = 'idle'
        self.started = None
        self.waiting_since = None
        self.escape_token=None
        self.escape_started=None
        self.last = None
        self.cmd = None

    def stop(self, reason):
        if self.mode != 'closed':
            self.reason = reason
        self.mode = 'closed'
        self.cmd = None
        self.desired_yaw=0.

    def gate(self, name, value, now):
        if name not in ('armed', 'scan', 'localization'):
            raise ValueError(name)
        self.gates[name] = (value, now)
        if self.mode in ('running','paused','escaping') and (not value):
            self.stop(name + '_closed')

    def start(self, now):
        if self.mode != 'idle':
            return
        if not math.isfinite(now):
            self.stop('invalid_time')
            return
        for name in ('armed', 'scan', 'localization'):
            (value, stamp) = self.gates.get(name, (False, float('-inf')))
            if not value or not 0 <= now - stamp <= self.TIMEOUT:
                self.stop(name + '_not_ready')
                return
        self.mode = 'running'
        self.reason = 'waiting_command'
        self.started = now
        self.waiting_since = now
        self.cmd = None

    def pause(self, now):
        if self.mode in ('running','escaping'):
            self.escape_token=None
            self.mode='paused';self.reason='obstacle_pause';self.cmd=None;self.desired_yaw=0.

    def begin_escape(self, token, now):
        if self.mode!='paused' or not token or not math.isfinite(now):return
        self.mode='escaping';self.reason='waiting_escape';self.escape_token=token
        if self.escape_started is None:self.escape_started=now
        self.waiting_since=now;self.cmd=None;self.desired_yaw=0.

    def escape_command(self, token, vx, now):
        if self.mode!='escaping' or token!=self.escape_token:return
        if not all(math.isfinite(v) for v in (vx,now)) or vx not in (0.,.05):
            self.stop('unsupported_escape_velocity');return
        self.cmd=(vx,now);self.desired_yaw=0.

    def resume(self, now):
        if self.mode == 'paused':
            self.mode='running';self.reason='waiting_command';self.cmd=None;self.desired_yaw=0.
            self.waiting_since=now  # Only command grace; original session deadline remains.

    def cancel(self):
        self.stop('cancelled')

    def command(self, vx, vy, wz, now):
        if self.mode != 'running':
            return
        if not all((math.isfinite(v) for v in (vx, vy, wz, now))) or abs(vy) > 1e-09 or (not self.allow_yaw and abs(wz)>1e-9) or not (vx == 0.0 or .03 <= vx <= CRUISE_MAX_MPS + 1e-9):
            self.stop('unsupported_velocity')
            return
        # Preserve approved combined commands; out-of-envelope curvature
        # requests become bounded zero-translation turns.
        if abs(wz)>BODY_YAW_MAX_RADPS+1e-9:
            vx=0.
            wz=math.copysign(BODY_YAW_MAX_RADPS,wz)
        self.cmd = (vx, now)
        self.desired_yaw=wz if abs(wz)>1e-6 else 0.

    def tick(self, now):
        if not math.isfinite(now) or (self.last is not None and now < self.last):
            self.stop('clock_reversed')
        self.last = now
        if self.mode not in ('running','paused','escaping'):
            return (0.0, self.reason)
        for name in ('armed', 'scan', 'localization'):
            (value, stamp) = self.gates.get(name, (False, float('-inf')))
            if not value or not 0 <= now - stamp <= self.TIMEOUT:
                self.stop(name + '_stale')
                return (0.0, self.reason)
        if now - self.started >= self.DEADLINE:
            self.stop('deadline')
        elif self.mode=='escaping' and now-self.escape_started>=18.:
            self.stop('escape_deadline')
        elif self.mode=='paused':
            return (0., 'obstacle_pause')
        elif self.cmd is None:
            if now - self.waiting_since >= 2.0:
                self.stop('no_first_command')
            else:
                return (0.0, 'waiting_command')
        elif not 0 <= now - self.cmd[1] <= self.TIMEOUT:
            self.stop('command_timeout')
        if self.mode == 'closed':
            return (0.0, self.reason)
        return (self.cmd[0], 'forward' if self.cmd[0] else 'zero')

    def reset_after_stop(self, now):
        # A verified disarm may also be reset by the session after operator resume.
        if self.mode!='closed' or self.reason not in ('cancelled','armed_closed'):return False
        armed,stamp=self.gates.get('armed',(True,float('-inf')))
        if armed or not 0<=now-stamp<=self.TIMEOUT:return False
        self.mode='idle';self.reason='idle';self.started=None;self.cmd=None;self.desired_yaw=0.
        self.escape_started=None;self.escape_token=None
        return True
