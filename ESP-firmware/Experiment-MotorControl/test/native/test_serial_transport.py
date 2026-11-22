import importlib.util
import os
from pathlib import Path
import select
import threading
import unittest

spec = importlib.util.spec_from_file_location('pid_client', Path(__file__).resolve().parents[2] / 'tools/pid_client.py')
client = importlib.util.module_from_spec(spec)
spec.loader.exec_module(client)

class SerialProtocolTest(unittest.TestCase):
    def test_reject_bad_ascii_frames(self):
        for line in (b'OK STATUS', b'd:0,0', b'd:' + b'nan,' * 13 + b'0'):
            with self.assertRaises(ValueError):
                client.decode_serial_frame(line)

    @unittest.skipUnless(importlib.util.find_spec('serial'), 'pyserial is required')
    def test_fragmented_serial_telemetry_and_command_reply(self):
        master, slave = os.openpty()
        stop = threading.Event()
        received = []
        arrived = threading.Event()
        line = b'd:' + b','.join(str(i).encode() for i in range(14)) + b'\n'

        def fake_board():
            while not stop.is_set():
                if select.select([master], [], [], 0.1)[0]:
                    text = os.read(master, 256)
                    if b'STATUS\n' in text:
                        os.write(master, b'boot message\r\nd:broken\n' + line[:17])
                        os.write(master, line[17:] + b'OK enabled=0\n')

        thread = threading.Thread(target=fake_board)
        thread.start()
        def on_frame(packet):
            received.append(client.decode_frame(packet))
            arrived.set()
        transport = None
        try:
            transport = client.SerialClient(os.ttyname(slave), 115200, on_frame)
            self.assertEqual(transport.command('STATUS'), 'OK enabled=0')
            self.assertTrue(arrived.wait(1))
            self.assertEqual(received, [tuple(float(i) for i in range(14))])
        finally:
            if transport:
                transport.close()
            stop.set()
            thread.join()
            os.close(master)
            os.close(slave)

if __name__ == '__main__':
    unittest.main()
