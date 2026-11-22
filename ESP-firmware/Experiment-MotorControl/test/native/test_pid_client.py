import importlib.util
from pathlib import Path
import struct
import unittest
import socket
import tempfile
import time
from types import SimpleNamespace
import csv

spec = importlib.util.spec_from_file_location('pid_client', Path(__file__).resolve().parents[2] / 'tools/pid_client.py')
client = importlib.util.module_from_spec(spec)
spec.loader.exec_module(client)

class ProtocolTest(unittest.TestCase):
    def test_frame_layout_and_channels(self):
        values = tuple(float(i) for i in range(14))
        packet = struct.pack('<14f', *values) + client.TAIL
        self.assertEqual(len(packet), 60)
        self.assertEqual(client.decode_frame(packet), values)
        self.assertEqual(len(client.CHANNELS), 17)

    def test_extended_reference_frame(self):
        values = tuple(float(i) for i in range(17))
        packet = struct.pack('<17f', *values) + client.TAIL
        self.assertEqual(len(packet), 72)
        self.assertEqual(client.decode_frame(packet), values)
        line = b'd:' + b','.join(str(v).encode() for v in values) + b'\n'
        self.assertEqual(client.decode_serial_frame(line), packet)

    def test_reject_truncated_or_bad_tail(self):
        for packet in (b'', bytes(60), bytes(59) + client.TAIL):
            with self.assertRaises(ValueError):
                client.decode_frame(packet)

    def test_udp_capture_csv_and_vofa_relay(self):
        with tempfile.TemporaryDirectory() as folder:
            receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            receiver.bind(('127.0.0.1', 0))
            receiver.settimeout(1)
            capture = client.Capture(SimpleNamespace(
                listen_port=0, forward_host='127.0.0.1',
                forward_port=receiver.getsockname()[1], csv=str(Path(folder) / 'trial.csv')))
            sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            packet = struct.pack('<14f', *range(14)) + client.TAIL
            try:
                sender.sendto(packet, ('127.0.0.1', capture.sock.getsockname()[1]))
                self.assertEqual(receiver.recv(2048), packet)
            finally:
                capture.close()
                receiver.close()
                sender.close()
            with capture.path.open() as handle:
                rows = list(csv.reader(handle))
            self.assertEqual(len(rows), 2)
            self.assertEqual(rows[0][1:], list(client.CHANNELS))
            self.assertEqual(tuple(map(float, rows[1][1:])), tuple(map(float, range(14))) + (0., 1., 0.))

if __name__ == '__main__':
    unittest.main()
