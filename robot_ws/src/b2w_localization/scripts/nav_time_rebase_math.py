"""Checks for one shared source-clock correction in the navigation branch."""

import math
from dataclasses import dataclass


NSEC = 1_000_000_000


def offset_nanoseconds(offset_sec):
    if not math.isfinite(offset_sec) or not 0.0 <= offset_sec <= 120.0:
        raise ValueError("source clock offset must be finite and within 0..120 s")
    return round(offset_sec * NSEC)


def corrected_stamp_ns(source_stamp_ns, offset_ns, now_ns, min_age_ns, max_age_ns):
    """Return the corrected stamp only while its age is within the input gate."""
    corrected = source_stamp_ns - offset_ns
    age = now_ns - corrected
    if corrected <= 0 or age < min_age_ns or age > max_age_ns:
        return None
    return corrected


def tf_publish_due(stamp_ns, previous_stamp_ns, minimum_interval_ns):
    if minimum_interval_ns <= 0:
        raise ValueError("TF minimum interval must be positive")
    return previous_stamp_ns is None or stamp_ns - previous_stamp_ns >= minimum_interval_ns


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def quaternion_yaw(x, y, z, w):
    values = (x, y, z, w)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("non-finite quaternion")
    norm = math.sqrt(sum(value * value for value in values))
    if not 0.95 <= norm <= 1.05:
        raise ValueError("unnormalized quaternion")
    x, y, z, w = (value / norm for value in values)
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def rotate_quaternion_world_yaw(x, y, z, w, delta_yaw):
    """Left-compose a world-Z yaw correction, preserving source tilt."""
    half = delta_yaw / 2.0
    c, s = math.cos(half), math.sin(half)
    return c * x - s * y, s * x + c * y, c * z + s * w, c * w - s * z


@dataclass(frozen=True)
class PlanarPose:
    stamp_ns: int
    x: float
    y: float
    yaw: float


class ContinuousOdom:
    """Integrate plausible source deltas, discarding one-frame map corrections.

    A rejected delta is removed from the local odom frame; the raw source is
    still re-anchored so subsequent real motion can continue. The map→odom
    localization layer, rather than local odom, owns global corrections.
    """

    def __init__(self, max_linear_speed=1.5, max_angular_speed=1.2,
                 noise_margin_m=0.01, noise_margin_rad=0.01,
                 max_gap_ns=50_000_000, max_consecutive_jumps=5):
        self.max_linear_speed = max_linear_speed
        self.max_angular_speed = max_angular_speed
        self.noise_margin_m = noise_margin_m
        self.noise_margin_rad = noise_margin_rad
        self.max_gap_ns = max_gap_ns
        self.max_consecutive_jumps = max_consecutive_jumps
        self.raw = None
        self.filtered = None
        self.consecutive_jumps = 0
        self.rejected_jumps = 0

    def step(self, current):
        if not all(math.isfinite(v) for v in (current.x, current.y, current.yaw)):
            return None, "nonfinite"
        if self.raw is None:
            self.raw = current
            self.filtered = current
            return current, "initialized"
        previous = self.raw
        self.raw = current
        dt_ns = current.stamp_ns - previous.stamp_ns
        if dt_ns <= 0 or dt_ns > self.max_gap_ns:
            self.consecutive_jumps = 0
            return None, "source_time_gap"
        dt = dt_ns / NSEC
        dx, dy = current.x - previous.x, current.y - previous.y
        dyaw = wrap_angle(current.yaw - previous.yaw)
        if (math.hypot(dx, dy) > self.noise_margin_m + self.max_linear_speed * dt or
                abs(dyaw) > self.noise_margin_rad + self.max_angular_speed * dt):
            self.consecutive_jumps += 1
            self.rejected_jumps += 1
            if self.consecutive_jumps >= self.max_consecutive_jumps:
                return None, "source_unstable"
            held = PlanarPose(current.stamp_ns, self.filtered.x,
                              self.filtered.y, self.filtered.yaw)
            self.filtered = held
            return held, "correction_removed"
        self.consecutive_jumps = 0
        c, s = math.cos(previous.yaw), math.sin(previous.yaw)
        local_x, local_y = c * dx + s * dy, -s * dx + c * dy
        c, s = math.cos(self.filtered.yaw), math.sin(self.filtered.yaw)
        result = PlanarPose(current.stamp_ns,
                            self.filtered.x + c * local_x - s * local_y,
                            self.filtered.y + s * local_x + c * local_y,
                            wrap_angle(self.filtered.yaw + dyaw))
        self.filtered = result
        return result, "ok"
