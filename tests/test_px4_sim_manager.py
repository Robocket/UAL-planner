"""Linux socket behavior used by the native and Docker simulator launcher."""
import socket
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control.px4_sim import check_port


@unittest.skipUnless(sys.platform == 'linux', 'Deployment targets Linux')
class SimulatorPorts(unittest.TestCase):
    def test_active_http_listener_is_rejected(self):
        with socket.socket() as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind(('127.0.0.1', 0))
            server.listen()
            with self.assertRaises(RuntimeError):
                check_port(server.getsockname()[1], socket.SOCK_STREAM)

    def test_closed_http_connections_allow_restart(self):
        with socket.socket() as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind(('127.0.0.1', 0))
            port = server.getsockname()[1]
            server.listen()
            with socket.create_connection(('127.0.0.1', port)) as client:
                connection, _ = server.accept()
                connection.close()  # Server actively closes: its port enters TIME_WAIT.
                self.assertEqual(client.recv(1), b'')
        check_port(port, socket.SOCK_STREAM)

    def test_active_dds_agent_port_is_rejected(self):
        with socket.socket(type=socket.SOCK_DGRAM) as server:
            server.bind(('127.0.0.1', 0))
            with self.assertRaises(RuntimeError):
                check_port(server.getsockname()[1], socket.SOCK_DGRAM)


if __name__ == '__main__':
    unittest.main()
