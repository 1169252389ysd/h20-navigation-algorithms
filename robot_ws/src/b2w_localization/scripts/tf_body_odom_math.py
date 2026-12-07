"""Estimate a planar base-frame twist from stamped odom->base_link poses.

This module has no ROS dependency so the time and jump gates can be tested
with synthetic transforms before connecting a real robot.
"""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class Pose2D:
    stamp: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class TwistEstimate:
    valid: bool
    reason: str
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


def validity_heartbeat(
    estimate: TwistEstimate,
    pose_stamp: Optional[float],
    now_sec: float,
    last_valid_stamp: Optional[float],
    max_age_sec: float,
) -> tuple[bool, Optional[float]]:
    """Retain a valid health heartbeat through a fresh repeated TF poll.

    A 20 Hz reader can observe a 10 Hz TF twice. Repeated TF must not produce
    a new velocity estimate, but should not interrupt a still-fresh odometry
    health signal. Any other estimator failure clears the heartbeat.
    """
    if estimate.valid and pose_stamp is not None:
        return True, pose_stamp
    if (
        estimate.reason == "duplicate_tf" and
        last_valid_stamp is not None and pose_stamp == last_valid_stamp and
        math.isfinite(now_sec) and now_sec - pose_stamp <= max_age_sec
    ):
        return True, last_valid_stamp
    return False, None


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class BodyTwistEstimator:
    """Finite-difference SE(2) poses and reject unusable time/pose samples."""

    def __init__(
        self,
        *,
        max_age_sec: float = 0.25,
        future_tolerance_sec: float = 0.05,
        max_gap_sec: float = 0.30,
        min_dt_sec: float = 0.01,
        max_linear_speed: float = 1.5,
        max_angular_speed: float = 1.2,
    ):
        values = (
            max_age_sec, future_tolerance_sec, max_gap_sec, min_dt_sec,
            max_linear_speed, max_angular_speed,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("estimator limits must be finite")
        if (
            max_age_sec <= 0 or future_tolerance_sec < 0 or max_gap_sec <= 0 or
            min_dt_sec <= 0 or min_dt_sec >= max_gap_sec or
            max_linear_speed <= 0 or max_angular_speed <= 0
        ):
            raise ValueError("invalid estimator limits")
        self.max_age_sec = max_age_sec
        self.future_tolerance_sec = future_tolerance_sec
        self.max_gap_sec = max_gap_sec
        self.min_dt_sec = min_dt_sec
        self.max_linear_speed = max_linear_speed
        self.max_angular_speed = max_angular_speed
        self.previous: Optional[Pose2D] = None
        self.last_now: Optional[float] = None

    def reset(self) -> None:
        self.previous = None

    def step(self, pose: Optional[Pose2D], now_sec: float) -> TwistEstimate:
        if not math.isfinite(now_sec):
            self.reset()
            self.last_now = None
            return TwistEstimate(False, "invalid_clock")
        if self.last_now is not None and now_sec < self.last_now - 1e-6:
            self.reset()
            self.last_now = now_sec
            return TwistEstimate(False, "clock_rollback")
        self.last_now = now_sec

        if pose is None:
            self.reset()
            return TwistEstimate(False, "missing_tf")
        if not all(math.isfinite(v) for v in (pose.stamp, pose.x, pose.y, pose.yaw)) or pose.stamp <= 0:
            self.reset()
            return TwistEstimate(False, "invalid_tf")
        age = now_sec - pose.stamp
        if age > self.max_age_sec:
            self.reset()
            return TwistEstimate(False, "stale_tf")
        if age < -self.future_tolerance_sec:
            self.reset()
            return TwistEstimate(False, "future_tf")

        if self.previous is None:
            self.previous = pose
            return TwistEstimate(False, "warming_up")

        dt = pose.stamp - self.previous.stamp
        if dt < -1e-9:
            self.reset()
            return TwistEstimate(False, "tf_rollback")
        if dt < self.min_dt_sec:
            # Keep the older baseline so a later sample can accumulate enough
            # time; no current velocity is released for duplicate TF samples.
            return TwistEstimate(False, "duplicate_tf")
        if dt > self.max_gap_sec:
            self.previous = pose
            return TwistEstimate(False, "sample_gap")

        dx_world = pose.x - self.previous.x
        dy_world = pose.y - self.previous.y
        dyaw = wrap_angle(pose.yaw - self.previous.yaw)
        linear_speed = math.hypot(dx_world, dy_world) / dt
        angular_speed = abs(dyaw) / dt
        if linear_speed > self.max_linear_speed or angular_speed > self.max_angular_speed:
            self.reset()
            return TwistEstimate(False, "pose_jump")

        c = math.cos(self.previous.yaw)
        s = math.sin(self.previous.yaw)
        dx_body = c * dx_world + s * dy_world
        dy_body = -s * dx_world + c * dy_world
        # SE(2) logarithm converts the observed arc to a body-frame twist.
        if abs(dyaw) < 1e-5:
            a = 1.0 - dyaw * dyaw / 6.0
            b = dyaw / 2.0 - dyaw ** 3 / 24.0
        else:
            a = math.sin(dyaw) / dyaw
            b = (1.0 - math.cos(dyaw)) / dyaw
        determinant = a * a + b * b
        vx = (a * dx_body + b * dy_body) / determinant / dt
        vy = (-b * dx_body + a * dy_body) / determinant / dt
        wz = dyaw / dt
        self.previous = pose
        return TwistEstimate(True, "ok", vx, vy, wz)
