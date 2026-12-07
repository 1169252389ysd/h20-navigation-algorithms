import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from nav_time_rebase_math import (
    NSEC, ContinuousOdom, PlanarPose, corrected_stamp_ns,
    offset_nanoseconds, quaternion_yaw, rotate_quaternion_world_yaw,
    tf_publish_due,
)


class TimeRebaseTest(unittest.TestCase):
    def test_common_offset_preserves_cloud_tf_spacing(self):
        now = 1_791_976_260 * NSEC
        offset = offset_nanoseconds(39.903)
        cloud = corrected_stamp_ns(now + offset - 155_000_000, offset, now, 0, 350_000_000)
        tf = corrected_stamp_ns(now + offset - 5_000_000, offset, now, -50_000_000, 250_000_000)
        self.assertEqual(tf - cloud, 150_000_000)

    def test_stale_and_future_frames_are_rejected(self):
        now = 1_791_976_260 * NSEC
        offset = offset_nanoseconds(39.903)
        self.assertIsNone(corrected_stamp_ns(now + offset - 400_000_000, offset, now, 0, 350_000_000))
        self.assertIsNone(corrected_stamp_ns(now + offset + 80_000_000, offset, now, -50_000_000, 250_000_000))

    def test_invalid_offset_is_rejected(self):
        for value in (-1.0, 121.0, float("nan")):
            with self.assertRaises(ValueError):
                offset_nanoseconds(value)

    def test_tf_rate_limit_keeps_first_and_50_hz_samples(self):
        self.assertTrue(tf_publish_due(1_000_000_000, None, 20_000_000))
        self.assertFalse(tf_publish_due(1_002_000_000, 1_000_000_000, 20_000_000))
        self.assertTrue(tf_publish_due(1_020_000_000, 1_000_000_000, 20_000_000))

    def test_continuous_odom_removes_correction_and_keeps_real_motion(self):
        odom = ContinuousOdom()
        a, state = odom.step(PlanarPose(1_000_000_000, 0.0, 0.0, 0.0))
        self.assertEqual(state, "initialized")
        b, state = odom.step(PlanarPose(1_002_000_000, 0.002, 0.0, 0.0))
        self.assertEqual(state, "ok")
        self.assertAlmostEqual(b.x, 0.002)
        c, state = odom.step(PlanarPose(1_004_000_000, 0.102, 0.0, 0.0))
        self.assertEqual(state, "correction_removed")
        self.assertAlmostEqual(c.x, 0.002)
        d, state = odom.step(PlanarPose(1_006_000_000, 0.104, 0.0, 0.0))
        self.assertEqual(state, "ok")
        self.assertAlmostEqual(d.x, 0.004)
        self.assertEqual(odom.rejected_jumps, 1)

    def test_continuous_odom_uses_local_delta_after_heading_correction(self):
        odom = ContinuousOdom()
        odom.step(PlanarPose(1_000_000_000, 0.0, 0.0, 0.0))
        held, state = odom.step(PlanarPose(1_002_000_000, 0.0, 0.0, 0.1))
        self.assertEqual(state, "correction_removed")
        self.assertAlmostEqual(held.yaw, 0.0)
        result, state = odom.step(PlanarPose(1_004_000_000, 0.002, 0.0, 0.1))
        self.assertEqual(state, "ok")
        self.assertAlmostEqual(result.x, 0.002 * math.cos(0.1), places=6)
        self.assertAlmostEqual(result.y, -0.002 * math.sin(0.1), places=6)

    def test_continuous_odom_fails_closed_on_gap_and_repeated_jumps(self):
        odom = ContinuousOdom(max_consecutive_jumps=2)
        odom.step(PlanarPose(1_000_000_000, 0.0, 0.0, 0.0))
        self.assertEqual(odom.step(PlanarPose(1_100_000_000, 0.2, 0.0, 0.0))[1], "source_time_gap")
        self.assertEqual(odom.step(PlanarPose(1_102_000_000, 0.3, 0.0, 0.0))[1], "correction_removed")
        self.assertEqual(odom.step(PlanarPose(1_104_000_000, 0.4, 0.0, 0.0))[1], "source_unstable")
        recovered, state = odom.step(PlanarPose(1_106_000_000, 0.402, 0.0, 0.0))
        self.assertEqual(state, "ok")
        self.assertAlmostEqual(recovered.x, 0.002)

    def test_yaw_correction_preserves_unit_quaternion(self):
        before = (0.0, 0.0, math.sin(0.2), math.cos(0.2))
        after = rotate_quaternion_world_yaw(*before, -0.1)
        self.assertAlmostEqual(quaternion_yaw(*after), 0.3)
        self.assertAlmostEqual(sum(value * value for value in after), 1.0)


if __name__ == "__main__":
    unittest.main()
