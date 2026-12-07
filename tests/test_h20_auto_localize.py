"""Exercise startup ordering with a virtual clock and no ROS participants."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from h20_auto_localize import AutoLocalizer


class StartupInputs(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        clock = patch('h20_auto_localize.time.monotonic', side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.auto = AutoLocalizer.__new__(AutoLocalizer)
        self.auto.data = {}
        self.auto.scans = []
        self.auto.report = {'initialpose_count': 0, 'motion_goals': 0}
        self.auto.pub = Mock()
        self.map_tf = False
        self.lidar_tf = True
        self.auto.buf = SimpleNamespace(can_transform=lambda target, source, stamp:
                                        self.map_tf if target == 'map' else self.lidar_tf)
        self.messages = {
            'map': object(), 'odom': object(),
            'scan': SimpleNamespace(header=SimpleNamespace(frame_id='lidar')),
            'valid': SimpleNamespace(data=False), 'armed': SimpleNamespace(data=False),
            'scan_gate': SimpleNamespace(data='ready:ok'),
            'gate': SimpleNamespace(data='{"mode":"idle"}'),
            'adapter': SimpleNamespace(data='{"stop":false}'),
        }

    def deliver(self, *keys):
        for key in keys:
            self.auto.receive(key, self.messages[key])

    def test_delayed_scan_gate_and_tf_after_map(self):
        self.deliver('map')
        self.lidar_tf = False

        def spin(seconds):
            self.now += seconds
            self.deliver('scan', 'odom', 'valid', 'armed', 'gate', 'adapter')
            if self.now >= 5:
                self.deliver('scan_gate')
            if self.now >= 6:
                self.lidar_tf = True
        self.auto.spin = spin
        self.assertFalse(self.auto.wait_for_inputs(timeout=7))
        self.assertGreaterEqual(self.now, 6)

    def test_manual_pose_becomes_healthy_without_automatic_seed(self):
        self.map_tf = True
        self.deliver(*self.messages)

        def spin(seconds):
            self.now += seconds
            self.messages['valid'].data = self.now >= 2.
            self.deliver(*self.messages)
        self.auto.spin = spin
        self.auto.run()
        self.assertEqual(self.auto.report['result'], 'reused_existing')
        self.auto.pub.publish.assert_not_called()

    def test_wait_reports_stale_data_and_preserves_observed_pose(self):
        self.map_tf = True
        self.deliver(*self.messages)

        def spin(seconds):
            self.now += seconds
            self.map_tf = False
            self.deliver(*(key for key in self.messages if key != 'scan_gate'))
        self.auto.spin = spin
        with self.assertRaisesRegex(ValueError, 'scan_gate.*map 到 base_link'):
            self.auto.wait_for_inputs(timeout=1.)
        self.auto.pub.publish.assert_not_called()

    def test_armed_fault_and_cancel_stop_before_all_inputs_exist(self):
        self.auto.spin = Mock(side_effect=AssertionError('unexpected wait'))
        for key, value, reason in (
                ('armed', True, '控制已使能'),
                ('scan_gate', 'latched:safety_fault', 'latched:safety_fault'),
                ('gate', '{"mode":"running"}', '任务门控'),
                ('adapter', '{"stop":true}', '适配器保护')):
            with self.subTest(key=key):
                self.auto.data.clear()
                self.auto.receive(key, SimpleNamespace(data=value))
                with self.assertRaisesRegex(ValueError, reason):
                    self.auto.wait_for_inputs()
        self.auto.data.clear()
        self.auto.abort_check = Mock(side_effect=RuntimeError('已取消'))
        with self.assertRaisesRegex(RuntimeError, '已取消'):
            self.auto.wait_for_inputs()
        self.auto.pub.publish.assert_not_called()


if __name__ == '__main__':
    unittest.main()
