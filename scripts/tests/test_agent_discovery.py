import importlib.util
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / 'agent_discovery.py'
spec = importlib.util.spec_from_file_location('agent_discovery', SCRIPT)
discovery = importlib.util.module_from_spec(spec)
spec.loader.exec_module(discovery)


class DiscoveryTest(unittest.TestCase):
    def test_wire_validation(self):
        request = bytes.fromhex('46425251010012345678')
        reply = discovery.reply_for(request, 8888, 0)
        self.assertEqual(reply, bytes.fromhex('4642524101001234567822b8'))
        for invalid in (request[:-1], request + b'x', b'x' + request[1:],
                        request[:4] + b'\x02' + request[5:],
                        discovery.REQUEST.pack(b'FBRQ', 1, 1, 1),
                        discovery.REQUEST.pack(b'FBRQ', 1, 0, 0)):
            self.assertIsNone(discovery.reply_for(invalid, 8888, 0))

    def start_service(self, *extra):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        proc = subprocess.Popen([sys.executable, str(SCRIPT), '--discovery-port', str(port),
                                 *extra], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True)
        self.addCleanup(self.stop, proc)
        return proc, port

    @staticmethod
    def stop(proc):
        if proc.poll() is None:
            proc.send_signal(signal.SIGTERM)
        proc.communicate(timeout=8)

    def query(self, proc, port):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.settimeout(0.15)
            deadline = time.monotonic() + 4
            while time.monotonic() < deadline:
                self.assertIsNone(proc.poll())
                sock.sendto(discovery.REQUEST.pack(b'FBRQ', 1, 0, 0x12345678),
                            ('127.0.0.1', port))
                try:
                    return sock.recvfrom(64)[0]
                except socket.timeout:
                    continue
        self.fail('No discovery reply')

    def test_attached_agent_is_never_stopped(self):
        proc, port = self.start_service('--attach-pid', str(os.getpid()))
        self.assertEqual(self.query(proc, port), bytes.fromhex('4642524101001234567822b8'))
        self.stop(proc)
        self.assertEqual(proc.returncode, 0)
        self.assertIsNotNone(discovery.process_identity(os.getpid()))

    def test_owned_agent_stops_with_responder(self):
        with tempfile.TemporaryDirectory() as directory:
            pidfile = Path(directory) / 'pid'
            code = ('import os, pathlib, time; '
                    'pathlib.Path(__import__("sys").argv[1]).write_text(str(os.getpid())); '
                    'time.sleep(60)')
            proc, port = self.start_service('--', sys.executable, '-c', code, str(pidfile))
            self.query(proc, port)
            deadline = time.monotonic() + 3
            while not pidfile.exists() and time.monotonic() < deadline:
                time.sleep(0.02)
            child = int(pidfile.read_text())
            self.stop(proc)
            self.assertIsNone(discovery.process_identity(child))

    def test_responder_exits_when_agent_exits(self):
        proc, port = self.start_service('--', sys.executable, '-c',
                                        'import time; time.sleep(0.4); raise SystemExit(7)')
        self.query(proc, port)
        proc.communicate(timeout=4)
        self.assertEqual(proc.returncode, 7)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('0.0.0.0', port))

    def test_responder_exits_when_attached_agent_exits(self):
        child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])
        self.addCleanup(self.stop, child)
        proc, port = self.start_service('--attach-pid', str(child.pid))
        self.query(proc, port)
        self.stop(child)
        proc.communicate(timeout=4)
        self.assertEqual(proc.returncode, 0)

    def test_occupied_discovery_port_does_not_start_agent(self):
        with tempfile.TemporaryDirectory() as directory, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('0.0.0.0', 0))
            marker = Path(directory) / 'unexpected-agent'
            command = 'from pathlib import Path; import sys; Path(sys.argv[1]).touch()'
            proc = subprocess.run([sys.executable, str(SCRIPT), '--discovery-port',
                                   str(sock.getsockname()[1]), '--', sys.executable,
                                   '-c', command, str(marker)],
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True, timeout=4)
            self.assertEqual(proc.returncode, 1)
            self.assertFalse(marker.exists())


if __name__ == '__main__':
    unittest.main()
