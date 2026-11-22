import dataclasses
import math
from pathlib import Path
import struct
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[4]/'ros2_packages/m1c1_lidar'))
from m1c1_lidar.protocol import ClockSync, Reassembler, decode


def fixture(suffix=''):
    data = Path('/tmp/lidar-wire-fixture.bin'+suffix).read_bytes()
    out = []
    while data:
        n = int.from_bytes(data[:2], 'little')
        out.append(data[2:2+n]); data = data[2+n:]
    return out


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.wire = fixture()
        self.chunks = [decode(b) for b in self.wire]

    def test_native_fixture_reorder_duplicate(self):
        a = Reassembler()
        self.assertIsNone(a.add(self.chunks[1], 1))
        self.assertIsNone(a.add(self.chunks[1], 1.01))
        scan = a.add(self.chunks[0], 1.02)
        self.assertEqual(len(scan.ranges), 720)
        self.assertEqual(scan.ranges[0], 1.0)
        self.assertTrue(math.isinf(scan.ranges[1]))
        self.assertIsNone(a.add(self.chunks[0], 1.03))
        self.assertEqual(a.stats['complete'], 1)
        self.assertEqual(a.stats['duplicates'], 2)
        self.assertLessEqual(max(map(len, self.wire)), 1200)

    def test_missing_fragment_never_publishes(self):
        a = Reassembler()
        self.assertIsNone(a.add(self.chunks[0], 1))
        a.expire(1.4)
        self.assertEqual(a.stats['incomplete'], 1)
        self.assertIsNone(a.add(self.chunks[1], 1.5))
        self.assertEqual(a.stats['complete'], 0)

    def test_sparse_native_preserves_empty_bins(self):
        wire = fixture('.sparse')
        self.assertEqual(len(wire), 1)
        a = Reassembler()
        scan = a.add(decode(wire[0]), 1)
        self.assertTrue(scan.header.sparse)
        self.assertEqual(len(scan.ranges), 720)
        self.assertEqual(scan.ranges[0], 1.0)
        self.assertTrue(math.isinf(scan.ranges[1]))
        self.assertLess(sum(map(len, wire)), sum(map(len, self.wire)))

    def test_dense_sparse_fragmentation(self):
        wire = fixture('.dense-sparse')
        self.assertEqual(len(wire), 2)
        self.assertLessEqual(max(map(len, wire)), 1200)
        a = Reassembler()
        for packet in reversed(wire):
            scan = a.add(decode(packet), 1)
        self.assertEqual(scan.ranges, [1.0]*720)

    def test_sparse_mask_validation(self):
        with self.assertRaisesRegex(ValueError, 'mask'):
            decode(fixture('.sparse')[0][:65])
        data = bytearray(fixture('.dense-sparse')[0])
        count = struct.unpack_from('<H', data, 32)[0]
        self.assertNotEqual(count%8, 0)
        data[64+(count+7)//8-1] |= 0x80
        with self.assertRaisesRegex(ValueError, 'padding'):
            decode(data)

    def test_reserved_flags_rejected(self):
        data = bytearray(self.wire[0]); data[5] |= 1
        with self.assertRaisesRegex(ValueError, 'unsupported'):
            decode(data)

    def test_crc_and_bounds(self):
        data = bytearray(self.wire[0]); data[-1] ^= 1
        with self.assertRaisesRegex(ValueError, 'CRC'): decode(data)
        data = bytearray(self.wire[0]); struct.pack_into('<H', data, 30, 719)
        with self.assertRaisesRegex(ValueError, 'bounds'): decode(data)
        with self.assertRaises(ValueError): decode(self.wire[0][:-1])

    def test_overlap_and_conflicting_metadata(self):
        a = Reassembler(); a.add(self.chunks[0], 1)
        self.assertIsNone(a.add(dataclasses.replace(self.chunks[1], offset=0), 1.01))
        self.assertEqual(a.stats['conflicts'], 1)
        a.add(self.chunks[0], 2)
        a.add(dataclasses.replace(self.chunks[1], period_us=150000), 2.01)
        self.assertEqual(a.stats['conflicts'], 2)

    def test_reboot_and_scan_id_wrap(self):
        a = Reassembler()
        for c in self.chunks: scan = a.add(dataclasses.replace(c, scan_id=0xffffffff), 1)
        self.assertIsNotNone(scan)
        for c in self.chunks: scan = a.add(dataclasses.replace(c, scan_id=0), 1.1)
        self.assertIsNotNone(scan)
        self.assertEqual(a.stats['sequence_gaps'], 0)
        a.reset(99)
        self.assertIsNone(a.add(self.chunks[0], 2))
        self.assertEqual(a.stats['old_session'], 1)
        for c in self.chunks: scan = a.add(dataclasses.replace(c, boot=99, scan_id=1), 2.1)
        self.assertIsNotNone(scan)

    def test_clock_sync_and_high_uptime(self):
        s = ClockSync()
        device = (1<<32)+500000
        host = 100000000000000
        req = s.request(host)
        token = struct.unpack_from('<I', req, 4)[0]
        self.assertTrue(s.response(struct.pack('<4sIIQQ', b'MLSY', 7, token,
                                              device, device+100), host+2100000))
        # 2ms RTT excluding 100us board processing, symmetric 1ms each way.
        self.assertEqual(s.best(host+2100000)[1], 2000000)
        self.assertEqual(s.to_host_ns(device, host+2100000), host+1000000)
        self.assertIsNone(s.best(host+21000000001))
        self.assertFalse(s.response(b'bad', host))


if __name__ == '__main__': unittest.main()
