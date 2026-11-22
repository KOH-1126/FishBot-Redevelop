"""Versioned M1C1 UDP transport. No dependency on ROS or the old driver."""
from collections import Counter, deque
from dataclasses import dataclass
import math
import struct
import zlib

HEADER = struct.Struct('<4sBBHIIQIHHHHIIIQHHI')
SYNC = struct.Struct('<4sIIQQ')
assert HEADER.size == 64


@dataclass(frozen=True)
class Chunk:
    boot: int
    scan_id: int
    ray0_us: int
    period_us: int
    bins: int
    offset: int
    count: int
    points: int
    good: int
    bad: int
    overruns: int
    send_us: int
    min_mm: int
    max_mm: int
    sparse: bool
    payload: bytes

    @property
    def identity(self):
        return (self.boot, self.scan_id, self.ray0_us, self.period_us, self.bins,
                self.points, self.good, self.bad, self.overruns,
                self.min_mm, self.max_mm, self.sparse)


def decode(data):
    if len(data) < HEADER.size or len(data) > 1200:
        raise ValueError('invalid datagram size')
    (magic, version, flags, header_size, boot, scan_id, ray0, period, bins,
     offset, count, points, good, bad, overruns, send, minimum, maximum, crc) = HEADER.unpack_from(data)
    if magic != b'MLSC' or version != 1 or header_size != HEADER.size or flags & ~2:
        raise ValueError('unsupported protocol')
    stride = 2
    if not (2 <= bins <= 1440 and 0 < count <= bins and offset+count <= bins):
        raise ValueError('invalid bin bounds')
    mask_size = (count+7)//8 if flags & 2 else 0
    if len(data) < HEADER.size+mask_size:
        raise ValueError('truncated validity mask')
    if mask_size and count%8 and data[HEADER.size+mask_size-1] >> (count%8):
        raise ValueError('nonzero mask padding')
    present = sum(b.bit_count() for b in data[64:64+mask_size]) if mask_size else count
    if len(data) != HEADER.size + mask_size + present*stride:
        raise ValueError('invalid payload length')
    if not (50000 <= period <= 500000 and points >= 100 and 0 < minimum < maximum):
        raise ValueError('invalid scan metadata')
    if ray0 > send or send-ray0 > 1000000:
        raise ValueError('invalid acquisition timestamp')
    actual_crc = zlib.crc32(data[64:], zlib.crc32(data[:60]))
    if actual_crc != crc:
        raise ValueError('CRC mismatch')
    return Chunk(boot, scan_id, ray0, period, bins, offset, count, points, good,
                 bad, overruns, send, minimum, maximum, bool(flags & 2), data[64:])


@dataclass
class Scan:
    header: Chunk
    ranges: list


class Reassembler:
    def __init__(self, timeout=0.35):
        self.timeout = timeout
        self.stats = Counter()
        self.pending = {}
        self.boot = None
        self.last_id = None

    def reset(self, boot):
        self.stats['incomplete'] += len(self.pending)
        self.pending.clear()
        self.boot = boot
        self.last_id = None

    def expire(self, now):
        for key in list(self.pending):
            if now-self.pending[key]['time'] > self.timeout:
                del self.pending[key]
                self.stats['incomplete'] += 1

    def add(self, c, now):
        self.expire(now)
        if self.boot is None:
            self.reset(c.boot)
        if c.boot != self.boot:
            self.stats['old_session'] += 1
            return None
        if self.last_id is not None and (c.scan_id-self.last_id) & 0xffffffff >= 0x80000000:
            self.stats['late'] += 1
            return None
        if c.scan_id == self.last_id:
            self.stats['duplicates'] += 1
            return None
        key = c.scan_id
        if key not in self.pending:
            if len(self.pending) >= 4:
                del self.pending[next(iter(self.pending))]
                self.stats['incomplete'] += 1
            self.pending[key] = dict(time=now, header=c, parts={}, seen=set())
        p = self.pending[key]
        if p['header'].identity != c.identity:
            del self.pending[key]
            self.stats['conflicts'] += 1
            return None
        if c.offset in p['parts']:
            if p['parts'][c.offset] == (c.count, c.payload):
                self.stats['duplicates'] += 1
            else:
                del self.pending[key]
                self.stats['conflicts'] += 1
            return None
        indices = set(range(c.offset, c.offset+c.count))
        if indices & p['seen']:
            del self.pending[key]
            self.stats['conflicts'] += 1
            return None
        p['parts'][c.offset] = (c.count, c.payload)
        p['seen'].update(indices)
        if len(p['seen']) != c.bins:
            return None
        ranges = [math.inf]*c.bins
        stride = 2
        for off, (count, payload) in p['parts'].items():
            mask_size = (count+7)//8 if c.sparse else 0
            pos = mask_size
            for i in range(count):
                if c.sparse and not payload[i//8] & (1 << (i%8)):
                    continue
                distance = struct.unpack_from('<H', payload, pos)[0]
                if c.min_mm <= distance <= c.max_mm:
                    ranges[off+i] = distance/1000.0
                pos += stride
        del self.pending[key]
        if self.last_id is not None:
            self.stats['sequence_gaps'] += (c.scan_id-self.last_id-1) & 0xffffffff
        self.last_id = c.scan_id
        self.stats['complete'] += 1
        return Scan(c, ranges)


class ClockSync:
    """NTP-style minimum-RTT clock mapping; no board wall clock is needed."""
    def __init__(self):
        self.sent = {}
        self.samples = deque(maxlen=20)
        self.boot = None
        self.token = 0

    def request(self, now_ns):
        self.token = (self.token+1) & 0xffffffff
        self.sent[self.token] = now_ns
        self.sent = {k: v for k, v in self.sent.items() if now_ns-v < 5000000000}
        return b'MLHI' + struct.pack('<I', self.token)

    def response(self, data, now_ns):
        if len(data) != SYNC.size:
            return False
        magic, boot, token, receive_us, send_us = SYNC.unpack(data)
        sent_ns = self.sent.pop(token, None)
        if magic != b'MLSY' or sent_ns is None or send_us < receive_us:
            return False
        rtt = now_ns-sent_ns-(send_us-receive_us)*1000
        if rtt < 0 or rtt > 200000000:
            return False
        if self.boot != boot:
            self.samples.clear()
            self.boot = boot
        offset = (sent_ns+now_ns)//2 - (receive_us+send_us)*500
        self.samples.append((now_ns, rtt, offset))
        return True

    def best(self, now_ns):
        fresh = [s for s in self.samples if 0 <= now_ns-s[0] <= 20000000000]
        return min(fresh, key=lambda s: s[1]) if fresh else None

    def to_host_ns(self, device_us, now_ns):
        best = self.best(now_ns)
        return device_us*1000+best[2] if best else None
