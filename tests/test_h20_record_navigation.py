"""Exercise recorder supervision offline, with no camera or ROS process."""
import io
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import h20_record_navigation as recorder


class WindowVideoTests(unittest.TestCase):
    def test_badmatch_restarts_only_video_and_preserves_old_segments(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp) / 'session'
            archive = Path(temp) / 'worklog'
            now = 0.
            stop_at = 125.
            signals = {}
            children = []
            starts = []

            def handler(signum, fn):
                signals[signum] = fn

            def clock_step(seconds):
                nonlocal now
                now += seconds
                if now >= stop_at:
                    signals[signal.SIGTERM]()

            def window(_pid):
                if now < 3:
                    return '123'
                if now > 100:
                    return '456'
                return None  # The RViz window remains hidden for over 90 seconds.

            def spawn(command, **kwargs):
                child = Mock(args=command)
                child.poll.return_value = None
                child.send_signal.side_effect = lambda sig: self.assertGreaterEqual(now, stop_at)
                children.append(child)
                if command[0] == 'gst-launch-1.0':
                    starts.append(command)
                    if len(starts) == 1:
                        (folder / 'rviz_000.webm').write_bytes(b'part one')
                        (folder / 'rviz_001.webm').write_bytes(b'part two')
                        child.poll.side_effect = lambda: 1 if now >= 3 else None
                    else:
                        (folder / 'rviz_002.webm').write_bytes(b'recovered')
                return child

            with patch.object(recorder.signal, 'signal', side_effect=handler), \
                 patch.object(recorder.time, 'monotonic', side_effect=lambda: now), \
                 patch.object(recorder.time, 'sleep', side_effect=clock_step), \
                 patch.object(recorder, 'rviz_window', side_effect=window), \
                 patch.object(recorder.subprocess, 'Popen', side_effect=spawn), \
                 patch.object(recorder, 'configured_root', return_value=archive), \
                 patch.object(recorder, 'begin_recording', return_value=archive), \
                 patch.object(recorder, 'finish_recording', return_value=True) as finish:
                recorder.record(os.getpid(), folder)
            self.assertEqual(len(children), 4)
            self.assertEqual(children[0].args[0], 'ros2')
            self.assertIn('--observe-sport', children[1].args)
            for child in (children[0], children[1], children[3]):
                child.send_signal.assert_called_once_with(signal.SIGINT)
                child.wait.assert_called_once()
            children[2].send_signal.assert_not_called()
            self.assertIn('xid=123', starts[0])
            self.assertIn('start-index=0', starts[0])
            self.assertIn('xid=456', starts[1])
            self.assertIn('start-index=2', starts[1])
            self.assertEqual((folder / 'rviz_000.webm').read_bytes(), b'part one')
            self.assertEqual((folder / 'rviz_001.webm').read_bytes(), b'part two')
            log = (folder / 'recording.log').read_text()
            self.assertIn('视频间断', log)
            self.assertIn('已写入 rviz_002.webm', log)
            finish.assert_called_once_with(archive, folder)

    def test_discovery_and_spawn_errors_retry_with_bounded_backoff(self):
        with tempfile.TemporaryDirectory() as temp:
            video = recorder.WindowVideo(Path(temp), io.StringIO())
            errors = [subprocess.TimeoutExpired('xwininfo', 2), '15', None, None, None, None]
            with patch.object(recorder, 'rviz_window', side_effect=errors) as discover, \
                 patch.object(recorder.subprocess, 'Popen', side_effect=FileNotFoundError()) as spawn:
                for now in (0, .5, 1., 3., 7., 15., 30.):
                    video.poll(7, now)
                self.assertEqual(discover.call_count, 6)
                self.assertEqual(spawn.call_count, 1)
                self.assertEqual(video.retry_at, 45.)
                self.assertIsNone(video.child)

    def test_only_viewable_window_with_matching_pid_can_be_captured(self):
        tree = '\n'.join(f'  0x{x} "Test - RViz"' for x in (10, 11, 12))
        replies = [tree, '_NET_WM_PID = 155', '_NET_WM_PID = 444',
                   'Map State: IsUnMapped', '_NET_WM_PID = 444', 'Map State: IsViewable']
        with patch.object(recorder.subprocess, 'check_output', side_effect=replies):
            self.assertEqual(recorder.rviz_window(444), str(0x12))


if __name__ == '__main__':
    unittest.main()
