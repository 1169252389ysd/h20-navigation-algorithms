import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from h20_stationary_probe import StationaryWindow


class StationaryProbeTests(unittest.TestCase):
    def setUp(self):
        self.watch = StationaryWindow()
        self.tick = 0
        self.epoch = 1_000_000_000_000

    def sample(self, *, armed=False, age=0., speed=.0008, turn=.002, pose=(1., 2., .05)):
        now = self.tick / 20.
        ros = self.epoch + self.tick * 50_000_000
        self.watch.observe_armed(armed, now)
        self.watch.observe_odom(ros - round(age*1e9), pose, speed, turn, now)
        self.tick += 1
        return self.watch.evaluate(now, ros)

    def test_two_seconds_of_dual_fresh_data(self):
        for _ in range(40):
            self.assertFalse(self.sample(age=.06)['ready'])
        r = self.sample(age=.06)
        self.assertTrue(r['ready'])
        self.assertEqual(r['stable_seconds'], 2.)
        self.assertEqual(r['armed_count'], 41)
        self.assertAlmostEqual(r['valid_until_monotonic']-r['checked_monotonic'], .44)

    def test_armed_motion_and_pose_excursion_restart_timer(self):
        for key in ({'armed': True}, {'speed': .02}, {'turn': -.04},
                    {'pose': (1.045, 2., .05)}, {'pose': (1., 2., math.radians(9))}):
            with self.subTest(key=key):
                self.setUp()
                for _ in range(44):
                    self.sample()
                self.assertFalse(self.sample(**key)['ready'])
                self.assertFalse(self.sample()['ready'])

    def test_stale_or_future_stamp_and_missing_topics(self):
        for age in (.51, -.11):
            with self.subTest(age=age):
                self.setUp()
                for _ in range(45):
                    self.assertFalse(self.sample(age=age)['ready'])
        self.setUp()
        self.watch.observe_armed(False, 1.)
        self.assertIn('里程计', self.watch.evaluate(1., self.epoch)['reason'])
        self.assertIn('控制使能', self.watch.evaluate(1.51, self.epoch)['reason'])
        for _ in range(45):
            self.sample()
        # Frozen source data cannot keep a check valid by arriving again.
        self.watch.observe_odom(self.watch.odom_stamp, (1., 2., .05), .001, 0., 2.2)
        self.assertFalse(self.watch.evaluate(2.2, self.watch.odom_stamp)['ready'])

    def test_arrival_gap_does_not_count_toward_stable_interval(self):
        for _ in range(28):
            self.sample()
        self.tick += 15
        self.assertFalse(self.sample()['ready'])
        self.assertEqual(self.watch.since, (self.tick - 1) / 20.)


if __name__ == '__main__':
    unittest.main()
