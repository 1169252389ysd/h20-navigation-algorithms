"""Fail-closed health checks, not a proof of correct map matching.

Receipt times use monotonic time. Source stamps use ROS time. A quiet pose
stream is normal at rest; map->odom must still advance with incoming scans.
"""
from bisect import bisect_left
from collections import deque
import math


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class UpdateCheck:
    """Evaluate only the missing-pose condition, assuming other inputs are healthy."""
    def __init__(self, distance, angle, timeout):
        self.distance = distance
        self.angle = angle
        self.timeout = timeout
        self.reference = None
        self.reference_stamp = -math.inf
        self.latest_scan_stamp = -math.inf
        self.crossing = None
        self.recent = deque()
        self.alarm_at = None
        self.alarm_crossing = None
        self.first_crossing = None
        self.max_excursion = [0.] * 4

    def pose(self, stamp, position):
        if stamp <= self.reference_stamp:
            return
        self.reference = position
        self.reference_stamp = stamp
        if self.crossing and stamp >= self.crossing[1]:
            self.crossing = None
        while self.recent and self.recent[0][1] <= stamp:
            self.recent.popleft()
        for sample in self.recent:
            self.compare(*sample)

    def scan(self, now, stamp, position):
        if stamp <= self.latest_scan_stamp:
            return
        self.latest_scan_stamp = stamp
        if stamp <= self.reference_stamp:
            return
        # The health node accepts AMCL outputs at most one second old.
        while self.recent and now - self.recent[0][0] > 2.:
            self.recent.popleft()
        self.recent.append((now, stamp, position))
        if self.reference is not None:
            self.compare(now, stamp, position)

    def compare(self, now, stamp, position):
        x, y, yaw = self.reference
        dx, dy = abs(position[0] - x), abs(position[1] - y)
        da = abs(math.remainder(position[2] - yaw, 2 * math.pi))
        self.max_excursion = list(map(max, self.max_excursion,
                                      (dx, dy, math.hypot(dx, dy), math.degrees(da))))
        if self.crossing is None and (max(dx, dy) > self.distance or da > self.angle):
            self.crossing = (now, stamp, 'xy' if max(dx, dy) > self.distance else 'yaw')
            if self.first_crossing is None:
                self.first_crossing = (now, self.crossing[2])

    def tick(self, now):
        if self.alarm_at is None and self.crossing and now - self.crossing[0] >= self.timeout:
            self.alarm_at = now
            self.alarm_crossing = (self.crossing[0], self.crossing[2])


def align(tf, stamps, stamp):
    i = bisect_left(stamps, stamp)
    if i < len(stamps) and stamps[i] == stamp:
        return tf[stamp][:3], tf[stamp][3]
    if i == 0 or i == len(stamps) or stamps[i] - stamps[i-1] > 300_000_000:
        raise ValueError(f'No bracketing odom TF at {stamp}')
    a, b = tf[stamps[i-1]], tf[stamps[i]]
    u = (stamp-stamps[i-1]) / (stamps[i]-stamps[i-1])
    return (a[0]+u*(b[0]-a[0]), a[1]+u*(b[1]-a[1]),
            a[2]+u*math.remainder(b[2]-a[2], 2*math.pi)), max(a[3], b[3])


class ScanAlignment:
    """Align scan and AMCL source stamps with the buffered odom->body transform."""
    def __init__(self):
        self.tf = {}
        self.stamps = []
        self.pending = deque()

    def transform(self, stamp, position, now):
        index = bisect_left(self.stamps, stamp)
        if stamp not in self.tf:
            self.stamps.insert(index, stamp)
        self.tf[stamp] = (*position, now)
        cutoff = self.stamps[-1] - 3_000_000_000
        while self.stamps[0] < cutoff:
            del self.tf[self.stamps.pop(0)]

    def submit(self, kind, stamp, now):
        self.pending.append((kind, stamp, now))

    def drain(self, gate, now):
        waiting = deque()
        for kind, stamp, receipt in self.pending:
            try:
                position, available = align(self.tf, self.stamps, stamp)
            except ValueError:
                if now - receipt < .35:
                    waiting.append((kind, stamp, receipt))
                elif kind == 'pose' and stamp > gate.updates.reference_stamp:
                    gate.fail('pose_odom_tf_missing')
                continue
            at = max(available, receipt)
            if kind == 'pose':
                gate.updates.pose(stamp, position)
            elif stamp > gate.updates.latest_scan_stamp:
                gate.updates.scan(at, stamp, position)
                gate.aligned_scan_time = at
        self.pending = waiting


class LocalizationHealth:
    def __init__(self, distance=.1, turn=.1):
        self.updates = UpdateCheck(distance, turn, 1.)
        self.aligned_scan_time = None
        self.odom_time=None; self.odom_ok=False
        self.tf_time=None; self.tf_stamp=None; self.tf_pose=None
        self.pose_time=None; self.pose_stamp=None; self.pose_ok=False
        self.pose_count=0; self.last_motion=None; self.motion_time=None
        self.ready=False; self.fault=None; self.good_since=None; self.last_tick=None

    def fail(self, reason):
        self.good_since=None
        if self.ready and self.fault is None:self.fault=reason

    def odom(self, t, valid):
        self.odom_time=t;self.odom_ok=valid
        if not valid:self.fail('odom_invalid')

    def pose(self, t, stamp, covariance, ros_now=None):
        now=t if ros_now is None else ros_now
        if not math.isfinite(stamp) or not -.1 <= now-stamp <= 1.0:
            self.pose_ok=False;self.fail('pose_stamp_invalid');return
        if self.pose_stamp is not None and stamp<=self.pose_stamp:return
        xx,xy,yy,aa=covariance
        finite=all(math.isfinite(v) for v in covariance)
        psd=finite and xx>0 and yy>0 and aa>0 and xx*yy>=xy*xy-1e-12
        largest=(xx+yy+math.hypot(xx-yy,2*xy))/2 if psd else float('inf')
        self.pose_ok=psd and largest<=.5**2 and aa<=math.radians(15)**2
        self.pose_stamp=stamp;self.pose_time=t
        if self.pose_ok:self.pose_count+=1
        else:self.pose_count=0;self.fail('pose_uncertain')

    def transform(self, t, stamp, pose, ros_now=None):
        now=t if ros_now is None else ros_now
        if not all(math.isfinite(v) for v in (stamp,*pose)) or not -.3 <= now-stamp <= .5:
            self.fail('map_tf_stamp_invalid');return
        if self.tf_stamp is not None and stamp<=self.tf_stamp:return
        if self.tf_pose is not None and self.ready:
            dx=pose[0]-self.tf_pose[0];dy=pose[1]-self.tf_pose[1]
            # Compare both map corrections at the same body position in odom.
            # A rotation about the robot can move the distant odom origin by metres.
            # Without recent odometry retain the conservative origin check.
            if self.last_motion is not None and 0. <= t-self.motion_time <= .3:
                x,y,_=self.last_motion
                dc=math.cos(pose[2])-math.cos(self.tf_pose[2])
                ds=math.sin(pose[2])-math.sin(self.tf_pose[2])
                dx+=dc*x-ds*y
                dy+=ds*x+dc*y
            if math.hypot(dx,dy)>.5 or abs(angle(pose[2]-self.tf_pose[2]))>math.radians(15):
                self.fail('map_correction_jump')
        self.tf_time=t;self.tf_stamp=stamp;self.tf_pose=pose

    def motion(self, t, pose):
        if not all(math.isfinite(v) for v in pose):self.fail('odom_nonfinite');return
        self.last_motion=pose; self.motion_time=t

    def reinitialize(self):
        self.fail('initialpose_after_ready')
        if not self.ready:
            self.updates = UpdateCheck(self.updates.distance, self.updates.angle, self.updates.timeout)
            self.aligned_scan_time = None
            self.pose_ok=False;self.pose_count=0;self.pose_stamp=None
            self.tf_time=None;self.tf_stamp=None;self.tf_pose=None

    def evaluate(self, t):
        if self.last_tick is not None and t<self.last_tick:self.fail('clock_rollback')
        self.last_tick=t
        if self.fault:return False,self.fault
        reason=None
        if not self.odom_ok or self.odom_time is None or t-self.odom_time>.3:reason='odom_stale'
        elif self.tf_time is None or t-self.tf_time>.5:reason='map_tf_stale'
        elif not self.pose_ok or self.pose_count<3:reason='pose_not_ready'
        elif self.aligned_scan_time is None or t-self.aligned_scan_time>.6:reason='localization_scan_or_odom_tf_stale'
        elif self.updates.reference is None:reason='pose_odom_tf_missing'
        elif self.updates.crossing and t-self.updates.crossing[0]>=self.updates.timeout:reason='pose_not_updating_while_moving'
        if reason:
            self.fail(reason);return False,self.fault or reason
        if self.good_since is None:self.good_since=t
        if not self.ready and t-self.good_since<.8:return False,'settling'
        self.ready=True
        return True,'ok'
