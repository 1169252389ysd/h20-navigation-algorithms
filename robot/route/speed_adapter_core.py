"""Bounded forward-only trial controller, independent of ROS.

All receipt times are monotonic seconds. Source odometry stamps are checked
against ROS time separately. Constants are a reviewed trial envelope, not a
claim about Unitree's general speed model. Bounded PI, no odometry scaling.
"""
from motion_limits import CRUISE_MAX_MPS, API_FORWARD_MAX, FEEDBACK_OVERSPEED_MPS
from dataclasses import dataclass
import math
from manual_pause_policy import is_soft_stop


@dataclass(frozen=True)
class Output:
    actuator_input: float
    state: str
    stop: bool
    desired_body_velocity: float = 0.
    raw_vx: float = 0.
    saturated: bool = False
    feedforward: float = 0.
    proportional: float = 0.
    integral: float = 0.


class SpeedAdapter:
    COMMAND_TIMEOUT = .25
    FEEDBACK_TIMEOUT = .25
    GATE_TIMEOUT = .25
    MIN_TARGET = .03
    MAX_TARGET = CRUISE_MAX_MPS
    MAX_INPUT = API_FORWARD_MAX
    OVERSPEED = FEEDBACK_OVERSPEED_MPS
    OVERSPEED_DURATION = .20
    STALL_SPEED = .005  # Measured forward m/s, independent of the PI guard below.
    STALL_DURATION = 3.
    KP = .6
    KI = .60
    I_MIN = -API_FORWARD_MAX  # permit cancelling the full feedforward
    I_MAX = .025
    I_RATE = .006  # positive integral rate cap stays unchanged
    I_RELEASE_RATE = .030  # negative integral rate: withdraw excess input faster
    FORWARD_BUILD_RATE = .08  # API input units/s; 0.004 per nominal 50ms tick
    FORWARD_RELEASE_RATE = 1.0

    def __init__(self):
        self.gates = {}
        self.cmd = None
        self.odom = None
        self.fault = ''
        self.last_ros = None
        self.last_tick = None
        self.motion_since = None
        self.slow_since = None
        self.fast_since = None
        self.stationary_since = None
        self.needs_neutral = True
        self.integral = 0.
        self.integral_tick = None
        self.forward_input = 0.
        self.forward_tick = None

    def fail(self, reason):
        if not self.fault or (is_soft_stop(self.fault) and not is_soft_stop(reason)):
            self.fault = reason
        self.clear_command()

    def clear_command(self):
        self.cmd = None
        self.motion_since = self.slow_since = None
        self.needs_neutral = True
        self.reset_integral()

    def reset_integral(self):
        self.integral = 0.
        self.integral_tick = None
        self.forward_input = 0.
        self.forward_tick = None

    def armed(self):
        return self.gates.get('armed', (False, 0.))[0]

    def gate(self, name, value, now):
        if name not in ('armed', 'scan', 'localization'):
            raise ValueError(name)
        old = self.gates.get(name)
        self.gates[name] = (value, now)
        if old is None or old[0] != value:
            self.clear_command()  # neither pause-time nor pre-arm commands replay
        if name == 'armed' and not value:
            self.fast_since = None
        if name == 'localization' and not value and self.armed():
            self.fail('localization_invalid')

    def command(self, vx, vy, wz, now):
        if (not all(math.isfinite(v) for v in (vx, vy, wz)) or
                vx < 0. or vx > self.MAX_TARGET + 1e-9 or
                abs(vy) > 1e-9 or abs(wz) > 1e-9):
            self.fail('unsupported_desired_velocity')
            return
        if self.needs_neutral:
            # Safety sees the adapter's zero during a pause. Therefore its
            # neutral check alone cannot prove the upstream producer stopped.
            # Require a fresh upstream zero after ALL gates reopen as well.
            ready = all(name in self.gates and self.gates[name][0] and
                        0. <= now-self.gates[name][1] <= self.GATE_TIMEOUT
                        for name in ('armed', 'scan', 'localization'))
            if vx != 0. or not ready:
                return
            self.needs_neutral = False
        self.cmd = (vx, now)
        if vx < self.MIN_TARGET:
            self.motion_since = self.slow_since = None
            self.reset_integral()

    def feedback(self, vx, vy, wz, stamp, ros_now, now):
        bad = (not all(math.isfinite(v) for v in (vx, vy, wz, stamp, ros_now)) or
               stamp <= 0. or not -.05 <= ros_now-stamp <= self.FEEDBACK_TIMEOUT or
               (self.odom is not None and stamp < self.odom[3]))
        if bad:
            if self.armed():
                self.fail('invalid_odometry')
            self.odom = None
            self.clear_command()
            return
        if self.odom is not None and stamp == self.odom[3]:
            return  # repeating a source sample cannot renew feedback freshness
        if self.odom is None or now-self.odom[4]>self.FEEDBACK_TIMEOUT:
            self.stationary_since = None
        if math.hypot(vx,vy)<=.015 and abs(wz)<=.03:
            if self.stationary_since is None:self.stationary_since=now
        else:self.stationary_since=None
        self.odom = (vx, vy, wz, stamp, now)
        # Sample every incoming raw odometry message, including during pauses.
        # Do not hide short overspeed sequences behind the 20 Hz output timer.
        if self.armed() and math.hypot(vx, vy) > self.OVERSPEED:
            if self.fast_since is None:
                self.fast_since = now
            if now - self.fast_since >= self.OVERSPEED_DURATION - 1e-9:
                self.fail('raw_overspeed')
        else:
            self.fast_since = None

    def stopped_fresh(self, now, ros_now):
        return (self.odom is not None and 0<=now-self.odom[4]<=self.FEEDBACK_TIMEOUT
                and -.05<=ros_now-self.odom[3]<=self.FEEDBACK_TIMEOUT
                and self.stationary_since is not None and now-self.stationary_since>=.5)

    def acknowledge_pause(self, now, ros_now):
        # Called only by an explicit operator-resume service. No auto reset.
        if self.fault and not is_soft_stop(self.fault):return False
        armed,at=self.gates.get('armed',(True,float('-inf')))
        if armed or not 0<=now-at<=self.GATE_TIMEOUT:return False
        if not self.stopped_fresh(now,ros_now):return False
        for name in ('scan','localization'):
            value,at=self.gates.get(name,(False,float('-inf')))
            if not value or not 0<=now-at<=self.GATE_TIMEOUT:return False
        self.fault='';self.fast_since=None;self.clear_command()
        return True

    def tick(self, now, ros_now):
        if self.last_tick is not None and now < self.last_tick:
            self.fail('monotonic_clock_reversed')
        if self.last_ros is not None and ros_now < self.last_ros - .001:
            self.fail('ros_clock_reversed')
        self.last_tick, self.last_ros = now, ros_now
        raw = self.odom[0] if self.odom else 0.
        desired = self.cmd[0] if self.cmd else 0.

        def result(state, value=0., saturated=False):
            return Output(value, self.fault or state, bool(self.fault), desired, raw, saturated)

        if self.fault:
            return result('fault')
        if not self.armed():
            self.clear_command()
            return result('disarmed')
        for name in ('armed', 'scan', 'localization'):
            v = self.gates.get(name)
            if v is None or not 0. <= now-v[1] <= self.GATE_TIMEOUT:
                self.fail(name + '_heartbeat_timeout')
                return result('fault')
        if not self.gates['localization'][0]:
            self.fail('localization_invalid')
            return result('fault')
        if (self.odom is None or not 0. <= now-self.odom[4] <= self.FEEDBACK_TIMEOUT or
                not -.05 <= ros_now-self.odom[3] <= self.FEEDBACK_TIMEOUT):
            self.fail('odometry_timeout')
            return result('fault')
        if not self.gates['scan'][0]:
            self.clear_command()
            return result('scan_paused')
        if self.cmd is None:
            return result('waiting_fresh_neutral' if self.needs_neutral else 'waiting_fresh_command')
        if not 0. <= now-self.cmd[1] <= self.COMMAND_TIMEOUT:
            self.fail('desired_command_timeout')
            return result('fault')
        if desired < self.MIN_TARGET:
            return result('zero' if desired == 0. else 'untrackable_low_target')
        if self.motion_since is None:
            self.motion_since = now
        if raw < self.STALL_SPEED:
            if self.slow_since is None:
                self.slow_since = now
            if now-self.slow_since >= self.STALL_DURATION:
                self.fail('no_progress')
                return result('fault')
        else:
            self.slow_since = None
        # Historic .15 -> .0315 and .20 -> .06885 are only initial estimates.
        feedforward = .15 + (desired-.0315) * .05 / (.06885-.0315)
        # Once body speed reaches its target, accumulated starting assistance
        # must not keep pushing. Negative learned trim remains available.
        if raw >= desired:
            self.integral = min(0., self.integral)
        error = desired - raw
        correction = max(-.03, min(.03, self.KP * error))
        dt = (0. if self.integral_tick is None else
              max(0., min(.1, now-self.integral_tick)))
        self.integral_tick = now
        rate = max(-self.I_RELEASE_RATE, min(self.I_RATE, self.KI * error))
        delta = rate * dt
        requested = feedforward + correction + self.integral
        # Do not wind up against saturation or accumulate a push while stuck.
        # The existing no-progress timeout still stops the trial.
        if ((delta > 0. and (raw < .01 or requested >= self.MAX_INPUT)) or
                (delta < 0. and requested <= 0.)):
            delta = 0.
        self.integral = max(self.I_MIN, min(self.I_MAX, self.integral + delta))
        requested = feedforward + correction + self.integral
        value = max(0., min(self.MAX_INPUT, requested))
        # Withdraw feedforward before the independent raw-overspeed latch.
        # This only reduces forward input; it never commands reverse motion.
        if raw > desired + .02:
            value = min(value, feedforward * max(0., (2.*desired-raw)/desired))
        # Rate-limit increases at the final API output, after FF/P/I. Stop and
        # fault paths above return immediate zero and reset via clear_command.
        output_dt = (.05 if self.forward_tick is None else
                     max(0., min(.1, now-self.forward_tick)))
        self.forward_tick = now
        rate = self.FORWARD_BUILD_RATE if value > self.forward_input else self.FORWARD_RELEASE_RATE
        step = rate * output_dt
        self.forward_input += max(-step, min(step, value-self.forward_input))
        value = self.forward_input
        saturated = requested >= self.MAX_INPUT
        return Output(value, 'saturated' if saturated else 'tracking', False,
                      desired, raw, saturated, feedforward, correction, self.integral)
