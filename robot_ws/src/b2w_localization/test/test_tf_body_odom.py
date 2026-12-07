"""Synthetic transform sequences for the candidate Nav2 body odometry."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from tf_body_odom_math import (  # noqa: E402
    BodyTwistEstimator, Pose2D, TwistEstimate, validity_heartbeat,
)


class BodyTwistEstimatorTest(unittest.TestCase):
    def setUp(self):
        self.estimator = BodyTwistEstimator(
            max_age_sec=0.25,
            future_tolerance_sec=0.05,
            max_gap_sec=0.30,
            max_linear_speed=1.5,
            max_angular_speed=1.2,
        )

    def prime(self, x=0.0, y=0.0, yaw=0.0):
        result = self.estimator.step(Pose2D(10.0, x, y, yaw), 10.01)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "warming_up")

    def test_straight_motion_in_rotated_base_frame(self):
        self.prime(yaw=math.pi / 2)
        result = self.estimator.step(Pose2D(10.1, 0.0, 0.1, math.pi / 2), 10.11)
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.vx, 1.0, places=6)
        self.assertAlmostEqual(result.vy, 0.0, places=6)
        self.assertAlmostEqual(result.wz, 0.0, places=6)

    def test_turn_in_place_and_curved_motion(self):
        self.prime()
        turn = self.estimator.step(Pose2D(10.1, 0.0, 0.0, 0.1), 10.11)
        self.assertTrue(turn.valid)
        self.assertAlmostEqual(turn.vx, 0.0, places=6)
        self.assertAlmostEqual(turn.vy, 0.0, places=6)
        self.assertAlmostEqual(turn.wz, 1.0, places=6)

        # Constant body-frame forward speed 1 m/s and yaw rate 1 rad/s.
        curve = self.estimator.step(
            Pose2D(
                10.2, math.sin(0.2) - math.sin(0.1),
                math.cos(0.1) - math.cos(0.2), 0.2,
            ), 10.21
        )
        self.assertTrue(curve.valid)
        self.assertAlmostEqual(curve.vx, 1.0, places=5)
        self.assertAlmostEqual(curve.vy, 0.0, places=5)
        self.assertAlmostEqual(curve.wz, 1.0, places=5)

    def test_reverse_motion(self):
        self.prime()
        result = self.estimator.step(Pose2D(10.1, -0.1, 0.0, 0.0), 10.11)
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.vx, -1.0, places=6)

    def test_timestamp_rollback_resets_estimate(self):
        self.prime()
        result = self.estimator.step(Pose2D(9.9, 0.1, 0.0, 0.0), 10.02)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "tf_rollback")
        next_result = self.estimator.step(Pose2D(10.1, 0.1, 0.0, 0.0), 10.11)
        self.assertFalse(next_result.valid)
        self.assertEqual(next_result.reason, "warming_up")

    def test_clock_rollback_and_transform_rollback(self):
        self.prime()
        clock_rollback = self.estimator.step(Pose2D(10.1, 0.0, 0.0, 0.0), 9.9)
        self.assertFalse(clock_rollback.valid)
        self.assertEqual(clock_rollback.reason, "clock_rollback")
        self.assertEqual(
            self.estimator.step(Pose2D(10.1, 0.0, 0.0, 0.0), 10.11).reason,
            "warming_up",
        )
        tf_rollback = self.estimator.step(Pose2D(10.05, 0.0, 0.0, 0.0), 10.12)
        self.assertFalse(tf_rollback.valid)
        self.assertEqual(tf_rollback.reason, "tf_rollback")

    def test_stale_future_missing_and_gap_fail_closed(self):
        self.prime()
        self.assertEqual(
            self.estimator.step(Pose2D(10.1, 0.0, 0.0, 0.0), 10.5).reason,
            "stale_tf",
        )
        self.assertEqual(
            self.estimator.step(Pose2D(11.0, 0.0, 0.0, 0.0), 10.51).reason,
            "future_tf",
        )
        self.assertEqual(self.estimator.step(None, 10.52).reason, "missing_tf")
        self.assertEqual(
            self.estimator.step(Pose2D(10.6, 0.0, 0.0, 0.0), 10.61).reason,
            "warming_up",
        )
        self.assertEqual(
            self.estimator.step(Pose2D(11.0, 0.0, 0.0, 0.0), 11.01).reason,
            "sample_gap",
        )

    def test_jump_rejected_then_reinitialized(self):
        self.prime()
        result = self.estimator.step(Pose2D(10.1, 0.8, 0.0, 0.0), 10.11)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "pose_jump")
        self.assertEqual(
            self.estimator.step(Pose2D(10.2, 0.8, 0.0, 0.0), 10.21).reason,
            "warming_up",
        )


class ValidityHeartbeatTest(unittest.TestCase):
    def test_duplicate_tf_stays_valid_only_while_recent(self):
        valid, last_stamp = validity_heartbeat(
            TwistEstimate(True, "ok"), 10.1, 10.11, None, 0.25)
        self.assertTrue(valid)
        self.assertEqual(last_stamp, 10.1)

        valid, last_stamp = validity_heartbeat(
            TwistEstimate(False, "duplicate_tf"), 10.1, 10.20, last_stamp, 0.25)
        self.assertTrue(valid)
        self.assertEqual(last_stamp, 10.1)

        valid, last_stamp = validity_heartbeat(
            TwistEstimate(False, "duplicate_tf"), 10.1, 10.36, last_stamp, 0.25)
        self.assertFalse(valid)
        self.assertIsNone(last_stamp)

    def test_missing_jump_and_wrong_duplicate_stamp_clear_validity(self):
        for reason, stamp in (
            ("duplicate_tf", 10.2), ("missing_tf", None),
            ("clock_rollback", 10.1), ("pose_jump", 10.1),
        ):
            with self.subTest(reason=reason, stamp=stamp):
                valid, last_stamp = validity_heartbeat(
                    TwistEstimate(False, reason), stamp, 10.12, 10.1, 0.25)
                self.assertFalse(valid)
                self.assertIsNone(last_stamp)

        valid, last_stamp = validity_heartbeat(
            TwistEstimate(False, "duplicate_tf"), 10.1, 10.12, None, 0.25)
        self.assertFalse(valid)
        self.assertIsNone(last_stamp)


if __name__ == "__main__":
    unittest.main()
