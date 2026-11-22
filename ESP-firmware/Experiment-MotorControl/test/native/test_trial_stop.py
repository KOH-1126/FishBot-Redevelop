"""A fake UDP board verifies the trial sends STOP after telemetry disappears."""
import json
import select
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import uuid
from pathlib import Path

class TrialStopTest(unittest.TestCase):
    def test_udp_telemetry_loss_sends_stop(self):
        root = Path(__file__).resolve().parents[2]
        board = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        board.bind(('127.0.0.1', 0))
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(('127.0.0.1', 0))
        listen_port = probe.getsockname()[1]
        probe.close()
        stop = threading.Event()
        commands = []
        name = 'test_stop_' + uuid.uuid4().hex

        def serve():
            peer = None
            enabled_at = None
            next_frame = 0
            while not stop.is_set():
                if select.select([board], [], [], .01)[0]:
                    packet, sender = board.recvfrom(2048)
                    text = packet.decode()
                    commands.append((text, time.monotonic()))
                    if text.startswith('SUB '):
                        peer = (sender[0], int(text.split()[1]))
                    if text == 'ENABLE':
                        enabled_at = time.monotonic()
                    board.sendto(('OK ' + text.split()[0]).encode(), sender)
                now = time.monotonic()
                if peer and now >= next_frame and (enabled_at is None or now - enabled_at < .08):
                    board.sendto(struct.pack('<14f', *([0.] * 14)) + bytes((0,0,128,127)), peer)
                    next_frame = now + .02

        thread = threading.Thread(target=serve)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as folder:
                plan = Path(folder) / 'plan.json'
                plan.write_text(json.dumps(dict(name=name, telemetry_timeout_s=.15,
                    stages=[dict(label='simulated_motion', commands=['ENABLE'], seconds=1.5)])))
                result = subprocess.run([sys.executable, str(root/'tools/run_trial.py'), str(plan),
                    '--host', '127.0.0.1', '--port', str(board.getsockname()[1]),
                    '--listen-port', str(listen_port)], capture_output=True, text=True, timeout=5)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('Telemetry missing/stale', result.stderr)
            armed_at = next(t for text, t in commands if text == 'ENABLE')
            stopped_at = next(t for text, t in commands if text == 'STOP' and t > armed_at)
            self.assertLess(stopped_at - armed_at, 1)
        finally:
            stop.set()
            thread.join()
            board.close()
            for file in (root/'captures').glob(name+'*'):
                file.unlink()

if __name__ == '__main__':
    unittest.main()
