"""Offline full-duplex/stop regressions; socket pairs only, no hardware access."""
from pathlib import Path
import socket
import sys
import time
import unittest
from unittest.mock import patch, Mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from real.ur_script_channel import ScriptCommandChannel
from UR_Robot import UR_Robot


def local_pair():
    client, server = socket.socketpair()
    try:
        client.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
    except BaseException:
        client.close()
        server.close()
        raise
    return client, server


class ChannelTests(unittest.TestCase):
    def test_negative_control_no_reader_blocks_a_full_duplex_peer(self):
        client, server = local_pair()
        try:
            server.settimeout(.05)
            with self.assertRaises(socket.timeout):
                server.sendall(b's'*1024*1024)
        finally:
            client.close()
            server.close()

    def test_receive_flood_is_drained_without_writes_and_command_is_sent_once(self):
        client, server = local_pair()
        with patch('real.ur_script_channel.socket.create_connection', return_value=client) as connect:
            channel = ScriptCommandChannel('not-a-real-robot')
        try:
            server.settimeout(2.)
            payload = b's'*1024*1024
            server.sendall(payload)
            end = time.monotonic()+2.
            while channel.communication_stats['received_bytes'] != len(payload) and time.monotonic()<end:
                time.sleep(.005)
            self.assertEqual(channel.communication_stats['received_bytes'], len(payload))
            server.settimeout(.05)
            with self.assertRaises(socket.timeout):
                server.recv(1)  # A read-only drain must not generate writes.
            channel.sendall(b'LOCAL_TEST_MARKER\n')
            self.assertEqual(server.recv(1024), b'LOCAL_TEST_MARKER\n')
            with self.assertRaises(socket.timeout):
                server.recv(1)
            connect.assert_called_once()
        finally:
            channel.close()
            server.close()
        self.assertFalse(channel.communication_stats['reader_alive'])
        with self.assertRaises(ConnectionError):
            channel.sendall(b'NEVER_REPLAY')

    def test_peer_eof_latches_failure_without_reconnect_or_replay(self):
        client, server = local_pair()
        with patch('real.ur_script_channel.socket.create_connection', return_value=client) as connect:
            channel = ScriptCommandChannel('not-a-real-robot')
            server.close()
            end = time.monotonic()+2.
            while not channel.communication_stats['closed'] and time.monotonic()<end:
                time.sleep(.005)
            with self.assertRaises(ConnectionError):
                channel.sendall(b'NEVER_REPLAY')
            connect.assert_called_once()
            channel.close()

    def test_stop_discards_old_channel_before_one_fresh_stop(self):
        events = []
        old = Mock()
        old.close.side_effect = lambda: events.append('old_closed')
        fresh = Mock()
        fresh.sendall.side_effect = lambda data: events.append(data)
        robot = UR_Robot.__new__(UR_Robot)
        robot.cmd_socket, robot.tcp_host_ip = old, 'mock'
        def new_channel(host):
            self.assertEqual(host, 'mock')
            events.append('fresh_created')
            return fresh
        with patch('UR_Robot.ScriptCommandChannel', side_effect=new_channel) as create:
            robot.stop_j()
        self.assertEqual(events, ['old_closed', 'fresh_created', b'stopj(0.5)\n'])
        old.sendall.assert_not_called()
        fresh.sendall.assert_called_once()
        create.assert_called_once()

    def test_stop_connect_failure_is_not_retried(self):
        robot = UR_Robot.__new__(UR_Robot)
        robot.cmd_socket, robot.tcp_host_ip = Mock(), 'mock'
        with patch('UR_Robot.ScriptCommandChannel', side_effect=ConnectionError('offline')) as create:
            with self.assertRaises(ConnectionError):
                robot.stop_j()
        create.assert_called_once()
        robot.cmd_socket.close.assert_called_once()
        robot.cmd_socket.sendall.assert_not_called()


if __name__ == '__main__':
    unittest.main()
