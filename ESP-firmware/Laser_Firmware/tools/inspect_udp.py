#!/usr/bin/env python3
"""Measure real hardware transport without requiring ROS. One UDP receiver at a time."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import socket
import statistics
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'ros2_packages/m1c1_lidar'))
from m1c1_lidar.protocol import ClockSync, Reassembler, decode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=20)
    ap.add_argument('--device-ip', default='')
    ap.add_argument('--output', type=Path)
    ap.add_argument('--raw', type=Path)
    args = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
    s.bind(('0.0.0.0', 8889)); s.settimeout(0.1)
    sync = ClockSync(); assembly = Reassembler(); counts = Counter()
    status = {}; periods = []; valid = []; minima = []; maxima = []; ages = []; rtts = []
    peer = args.device_ip; next_hello = 0; start = time.monotonic(); last = None
    raw = args.raw.open('w') if args.raw else None
    while time.monotonic()-start < args.seconds:
        now = time.monotonic()
        if now >= next_hello:
            s.sendto(sync.request(time.monotonic_ns()), (peer or '255.255.255.255', 8889))
            next_hello = now+1
        try:
            data, address = s.recvfrom(2048)
        except socket.timeout:
            assembly.expire(time.monotonic())
            continue
        now_ns = time.monotonic_ns()
        if address[1] != 8889 or (peer and address[0] != peer):
            continue
        if data[:4] == b'MLHI':
            continue
        counts[data[:4].decode(errors='replace')] += 1
        counts['bytes'] += len(data)
        if raw:
            raw.write(json.dumps(dict(monotonic_ns=now_ns, source=address, data=data.hex()))+'\n')
        if data[:4] == b'MLST':
            status = json.loads(data[4:]); peer = address[0]
        elif data[:4] == b'MLSY':
            if sync.response(data, now_ns):
                if assembly.boot != sync.boot: assembly.reset(sync.boot)
                rtts.append(sync.best(now_ns)[1]/1e6)
        elif data[:4] == b'MLSC':
            try: c = decode(data)
            except ValueError: counts['invalid'] += 1; continue
            scan = assembly.add(c, now_ns/1e9)
            if scan:
                last = scan
                periods.append(c.period_us/1e6)
                finite = [x for x in scan.ranges if math.isfinite(x)]
                valid.append(len(finite))
                if finite: minima.append(min(finite)); maxima.append(max(finite))
                stamp = sync.to_host_ns(c.ray0_us, now_ns)
                if stamp: ages.append((now_ns-stamp)/1e6)
    s.close()
    if raw: raw.close()
    summary = dict(duration_s=time.monotonic()-start, peer=peer, counts=dict(counts),
                   reassembly=dict(assembly.stats), status=status,
                   scans=len(periods), scan_hz=1/statistics.mean(periods) if periods else None,
                   mean_valid_bins=statistics.mean(valid) if valid else None,
                   nearest_m=min(minima) if minima else None, farthest_m=max(maxima) if maxima else None,
                   sync_best_rtt_ms=min(rtts) if rtts else None,
                   scan_age_ms_mean=statistics.mean(ages) if ages else None,
                   payload_bytes_per_s=counts['bytes']/args.seconds)
    if last:
        summary['last_scan'] = dict(ranges=[v if math.isfinite(v) else None for v in last.ranges],
                                    period_us=last.header.period_us)
    text = json.dumps(summary, indent=2, ensure_ascii=False)
    if args.output: args.output.write_text(text+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k != 'last_scan'}, indent=2, ensure_ascii=False))


if __name__ == '__main__': main()
