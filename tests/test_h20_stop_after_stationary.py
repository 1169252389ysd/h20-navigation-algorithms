"""Verify the H20-side decision through a local transport, with an inert stop marker."""
import contextlib
import io
import json
import shlex
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from h20_relocalize import stop_after_stationary
from h20_navigation_session import stop_script


class LocalProbeTransport:
    def __init__(self):
        self.events = []

    def exec_command(self, command, timeout):
        setup = shlex.split(command)[-1]
        program = shlex.split(setup)[-1]
        assert 'killpg' not in program  # The fixture cannot send process signals.
        stdout, stderr = io.StringIO(), io.StringIO()
        rc = 0
        with contextlib.redirect_stdout(stdout):
            try:
                exec(program, {'events': self.events})
            except RuntimeError as error:
                rc = 1
                stderr.write(str(error))
        channel = Mock()
        channel.exit_status_ready.return_value = True
        channel.recv_exit_status.return_value = rc
        out = io.BytesIO(stdout.getvalue().encode())
        out.channel = channel
        return io.BytesIO(), out, io.BytesIO(stderr.getvalue().encode())


class RemoteFreshnessGuard(unittest.TestCase):
    def run_probe(self, fresh, resample_ready):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        folder = Path(temp.name)
        scripts = folder / 'scripts'
        scripts.mkdir()
        code = f"""
from types import SimpleNamespace
time = SimpleNamespace(monotonic=lambda: 88.)
def stationary_sample():
    events.append('resample')
    return dict(ready={resample_ready}, reason='机身仍在运动', checked_monotonic=88.,
                valid_until_monotonic=88.45 if {resample_ready} else None)
"""
        (scripts / 'h20_stationary_probe.py').write_text(code)
        initial = dict(ready=True, checked_monotonic=87.7 if fresh else 81.,
                       valid_until_monotonic=88.2 if fresh else 81.45, reason='停稳')
        transport = LocalProbeTransport()
        with patch('h20_relocalize.ROOT', folder), patch('h20_relocalize.stop_script',
                return_value="verify_stationary_before_signal()\nevents.append('would_signal')") as stub:
            if fresh or resample_ready:
                stop_after_stationary(transport, folder, initial)
            else:
                with self.assertRaisesRegex(RuntimeError, '机身仍在运动'):
                    stop_after_stationary(transport, folder, initial)
        stub.assert_called_once_with(verify_stationary=True)
        report = json.loads((folder / 'onboard_stationary_before_stop.json').read_text())
        return transport.events, report

    def test_expired_positive_followed_by_motion_records_failure_and_cannot_signal(self):
        events, result = self.run_probe(False, False)
        self.assertEqual(events, ['resample'])
        self.assertFalse(result['ready'])
        self.assertIsNone(result['valid_until_monotonic'])

    def test_expired_positive_requires_new_pass(self):
        events, result = self.run_probe(False, True)
        self.assertEqual(events, ['resample', 'would_signal'])
        self.assertEqual(result['checked_monotonic'], 88.)

    def test_fresh_sample_kept_and_actual_stop_guard_directly_precedes_signal(self):
        events, result = self.run_probe(True, False)
        self.assertEqual(events, ['would_signal'])
        self.assertEqual(result['checked_monotonic'], 87.7)
        self.assertIn('  verify_stationary_before_signal()\n  os.killpg(pid,signal.SIGINT)',
                      stop_script(verify_stationary=True))
        self.assertNotIn('verify_stationary_before_signal', stop_script())


if __name__ == '__main__':
    unittest.main()
