"""Exercise SSH failure and progress reporting without contacting H20."""
import json
from pathlib import Path
import socket
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import paramiko

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import h20_navigation_session as session
import h20_relocalize as relocalize


class RecoveryStatusTests(unittest.TestCase):
    def test_transport_failure_stops_before_password_or_remote_commands(self):
        for error in (paramiko.SSHException('No existing session'),
                      paramiko.AuthenticationException('Authentication timeout.')):
            with self.subTest(error=error):
                client = Mock()
                sock = Mock(family=socket.AF_INET)
                client.connect.side_effect = error
                with patch.object(paramiko, 'SSHClient', return_value=client), \
                     patch.object(socket, 'create_connection', return_value=sock), \
                     patch.object(session.getpass, 'getpass') as prompt:
                    with self.assertRaisesRegex(RuntimeError, 'SSH'):
                        session.connect()
                client.close.assert_called_once()
                sock.close.assert_called_once()
                client.exec_command.assert_not_called()
                prompt.assert_not_called()

    def test_rejected_key_allows_password_and_reports_prompt(self):
        first, second = Mock(), Mock()
        first_sock, second_sock = Mock(family=socket.AF_INET), Mock(family=socket.AF_INET6)
        first.connect.side_effect = paramiko.AuthenticationException('key rejected')
        stages = []
        with patch.object(paramiko, 'SSHClient', side_effect=[first, second]), \
             patch.object(socket, 'create_connection', side_effect=[first_sock, second_sock]) as dial, \
             patch.object(session.getpass, 'getpass', return_value='example'):
            self.assertIs(session.connect(stages.append), second)
        self.assertTrue(any('等待 H20 登录密码' in stage for stage in stages))
        first.close.assert_called_once()
        first_sock.close.assert_called_once()
        second.close.assert_not_called()
        second_sock.close.assert_not_called()
        self.assertEqual(dial.call_count, 2)
        dial.assert_called_with((session.HOST, 22), timeout=35)
        for client, sock in ((first, first_sock), (second, second_sock)):
            client.load_system_host_keys.assert_called_once()
            sock.setsockopt.assert_any_call(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            options = client.connect.call_args.kwargs
            self.assertIs(options['sock'], sock)
            self.assertEqual((options['timeout'], options['banner_timeout'], options['auth_timeout']),
                             (40, 40, 35))
        first_sock.setsockopt.assert_any_call(socket.IPPROTO_IP, socket.IP_TOS, 0x10)
        second_sock.setsockopt.assert_any_call(socket.IPPROTO_IPV6, socket.IPV6_TCLASS, 0x10)
        self.assertFalse(second.connect.call_args.kwargs['allow_agent'])
        self.assertFalse(second.connect.call_args.kwargs['look_for_keys'])

    def test_connection_works_without_qos_permission(self):
        sock = Mock(family=socket.AF_INET)
        sock.setsockopt.side_effect = [None, PermissionError('traffic class unavailable')]
        client = Mock()
        with patch.object(paramiko, 'SSHClient', return_value=client), \
             patch.object(socket, 'create_connection', return_value=sock):
            self.assertIs(session.connect(), client)
        sock.close.assert_not_called()

    def test_dial_timeout_closes_partial_client_without_prompt(self):
        client = Mock()
        with patch.object(paramiko, 'SSHClient', return_value=client), \
             patch.object(socket, 'create_connection', side_effect=TimeoutError('timed out')), \
             patch.object(session.getpass, 'getpass') as prompt:
            with self.assertRaisesRegex(RuntimeError, 'SSH'):
                session.connect()
        client.close.assert_called_once()
        client.connect.assert_not_called()
        prompt.assert_not_called()

    def test_rejects_changed_host_key_without_password_fallback(self):
        client, sock = Mock(), Mock(family=socket.AF_INET)
        client.connect.side_effect = paramiko.BadHostKeyException(session.HOST, Mock(), Mock())
        with patch.object(paramiko, 'SSHClient', return_value=client), \
             patch.object(socket, 'create_connection', return_value=sock), \
             patch.object(session.getpass, 'getpass') as prompt:
            with self.assertRaises(paramiko.BadHostKeyException):
                session.connect()
        client.close.assert_called_once()
        sock.close.assert_called_once()
        prompt.assert_not_called()

    def test_status_file_preserves_failed_stage(self):
        def unavailable(progress):
            progress('正在连接 H20 SSH 并验证身份')
            raise TimeoutError('连接超时')

        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            folder = root / 'attempt'
            with patch.object(relocalize, 'ROOT', root), \
                 patch.object(relocalize, 'connect', side_effect=unavailable), \
                 patch.object(relocalize, 'recover_backend') as recover, \
                 patch.object(sys, 'argv', ['relocalize', '--output', str(folder)]):
                self.assertEqual(relocalize.main(), 2)
            recover.assert_not_called()
            status = json.loads((folder / 'status.json').read_text())
            self.assertFalse(status['success'])
            self.assertIn('SSH', status['stage'])
            self.assertIn('连接超时', status['message'])


if __name__ == '__main__':
    unittest.main()
