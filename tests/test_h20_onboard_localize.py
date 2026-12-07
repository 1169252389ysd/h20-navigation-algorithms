"""Exercise the seed permit, remote callback and SSH result handling offline."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import h20_onboard_localize as onboard
from h20_auto_localize import AutoLocalizer


class Channel:
    def __init__(self, events, fail_send=False):
        self.data = [(onboard.PREFIX + json.dumps(e) + '\n').encode() for e in events]
        self.writes = []
        self.fail_send = fail_send

    def settimeout(self, _timeout): pass
    def recv_stderr_ready(self): return False
    def recv_ready(self): return bool(self.data)
    def recv(self, _count): return self.data.pop(0)
    def sendall(self, data):
        self.writes.append(data)
        if self.fail_send:
            raise OSError('transport lost during write')
    def exit_status_ready(self): return not self.data
    def recv_exit_status(self): return 0
    def close(self): pass


class OnboardProtocol(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)

    def run_operation(self, channel, check=lambda: None):
        client = Mock()
        client.exec_command.return_value = (Mock(), SimpleNamespace(channel=channel), Mock())
        with patch.object(onboard, 'remote_command', return_value='local fixture'):
            return onboard.run_onboard(client, self.folder, check, lambda msg: None)

    def report(self):
        return json.loads((self.folder/'localization/result.json').read_text())

    def test_ambiguous_result_leaves_manual_action_without_seed(self):
        channel = Channel([dict(kind='result', report=dict(result='manual_required',
            reason='地图中有多个相似位置', initialpose_count=0, motion_goals=0))])
        with self.assertRaisesRegex(RuntimeError, '标一次.*无需再点重定位'):
            self.run_operation(channel)
        self.assertEqual(channel.writes, [])
        self.assertEqual(self.report()['initialpose_count'], 0)

    def test_cancel_before_ack_sends_nothing(self):
        channel = Channel([dict(kind='authorize_seed')])
        def check():
            if not channel.data:
                raise RuntimeError('确认前取消')
        with self.assertRaisesRegex(RuntimeError, '取消'):
            self.run_operation(channel, check)
        self.assertEqual(channel.writes, [])
        self.assertEqual(self.report()['initialpose_count'], 0)

    def test_disconnect_after_permit_is_not_retried(self):
        channel = Channel([dict(kind='authorize_seed')], fail_send=True)
        with self.assertRaisesRegex(RuntimeError, '发布结果待核对'):
            self.run_operation(channel)
        self.assertEqual(channel.writes, [b'A'])
        self.assertIsNone(self.report()['initialpose_count'])
        with self.assertRaises(FileExistsError):
            self.run_operation(channel)
        self.assertEqual(channel.writes, [b'A'])

    def test_duplicate_request_never_issues_second_permit(self):
        channel = Channel([dict(kind='authorize_seed'), dict(kind='authorize_seed')])
        with self.assertRaisesRegex(RuntimeError, '发布结果待核对'):
            self.run_operation(channel)
        self.assertEqual(channel.writes, [b'A'])

    def test_worker_rejects_stale_or_spent_permit(self):
        link = onboard.SeedPermit(Mock())
        link.check = Mock()
        link.granted = True
        link.expires = 5.
        with patch.object(onboard.time, 'monotonic', return_value=5.):
            with self.assertRaisesRegex(RuntimeError, '已过期'):
                link.consume()
        with patch.object(onboard.time, 'monotonic', return_value=4.):
            link.consume()
            with self.assertRaisesRegex(RuntimeError, '已过期'):
                link.consume()

    def test_external_seed_during_match_is_preserved_before_tf_arrives(self):
        node = AutoLocalizer.__new__(AutoLocalizer)
        node.subs = []
        node.n = Mock()
        node.report = {'initialpose_count': 0, 'motion_goals': 0}
        node.buf = Mock()
        node.buf.can_transform.return_value = False
        node.watch_manual_pose()
        node.n.create_subscription.call_args.args[2](Mock())
        node.wait_for_inputs = Mock(return_value=True)
        self.assertTrue(node.retain_external_pose())
        self.assertEqual(node.report, {'result': 'reused_existing', 'initialpose_count': 0,
                                      'motion_goals': 0})


if __name__ == '__main__':
    unittest.main()
