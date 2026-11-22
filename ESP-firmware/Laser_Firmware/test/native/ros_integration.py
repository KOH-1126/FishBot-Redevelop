#!/usr/bin/env python3
"""Run the real ROS node against an independent UDP device simulator."""
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
import zlib
os.environ['ROS_DOMAIN_ID'] = '73'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT.parents[1]/'ros2_packages/m1c1_lidar'))
from m1c1_lidar.protocol import HEADER
raw = Path('/tmp/lidar-wire-fixture.bin').read_bytes()
parts = []
while raw:
    n = int.from_bytes(raw[:2], 'little'); parts.append(raw[2:2+n]); raw = raw[2+n:]
raw = Path('/tmp/lidar-wire-fixture.bin.sparse').read_bytes()
sparse_parts = []
while raw:
    n = int.from_bytes(raw[:2], 'little'); sparse_parts.append(raw[2:2+n]); raw = raw[2+n:]

def packet(data, boot, scan_id, ray, send):
    h = list(HEADER.unpack_from(data))
    h[4] = boot; h[5] = scan_id; h[6] = ray; h[15] = send; h[18] = 0
    out = HEADER.pack(*h)+data[64:]
    crc = zlib.crc32(out[64:], zlib.crc32(out[:60]))
    return out[:60]+struct.pack('<I', crc)+out[64:]


def directional_packet(boot, scan_id, stamp):
    # Unequal ranges on the four wire axes expose reflection and one-bin shifts.
    markers = {0: 1000, 180: 2000, 360: 3000, 540: 4000}
    mask = bytearray(90)
    for index in markers:
        mask[index//8] |= 1 << (index%8)
    h = list(HEADER.unpack_from(sparse_parts[0]))
    h[2] = 2; h[9] = 0; h[10] = 720
    data = HEADER.pack(*h)+mask+b''.join(struct.pack('<H', mm) for mm in markers.values())
    return packet(data, boot, scan_id, stamp-100000, stamp)


def check_mount(scan):
    urdf = ROOT.parents[1]/'ros2_packages/fishbot_description/urdf/fishbot.urdf'
    origin = ET.parse(urdf).find("joint[@name='laser_joint']/origin")
    assert tuple(map(float, origin.attrib['xyz'].split())) == (-0.024, 0, 0.06065)
    roll, pitch, yaw = map(float, origin.attrib['rpy'].split())
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
                (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
                (-sp, cp*sr, cp*cr))
    c, s = math.cos(math.radians(12)), math.sin(math.radians(12))
    for column, expected in enumerate(((-c, s, 0), (s, c, 0), (0, 0, -1))):
        assert all(abs(rotation[row][column]-expected[row]) < 1e-9 for row in range(3))
    # Body-frame points relative to sensor origin: zero goes rear-left, and
    # asymmetric +/-90-degree returns must land on their physical sides.
    expected_points = {0: (-c, s, 0), 180: (4*s, 4*c, 0),
                       360: (3*c, -3*s, 0), 540: (-2*s, -2*c, 0)}
    assert sum(math.isfinite(v) for v in scan.ranges) == 4
    for index, expected in expected_points.items():
        angle = scan.angle_min+index*scan.angle_increment
        local = (scan.ranges[index]*math.cos(angle), scan.ranges[index]*math.sin(angle), 0)
        actual = [sum(rotation[row][col]*local[col] for col in range(3)) for row in range(3)]
        assert all(abs(a-b) < 1e-5 for a, b in zip(actual, expected)), (index, actual, expected)


def main():
    rclpy.init()
    node = rclpy.create_node('lidar_integration_test')
    scans = []
    node.create_subscription(LaserScan, '/test_lidar_scan', scans.append, qos_profile_sensor_data)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.2', 18889)); sock.setblocking(False)
    log = open('/tmp/lidar-ros-integration.log', 'w')
    child = subprocess.Popen([str(ROOT/'tools/run_lidar.sh'), '--ros-args',
        '-p', 'bind_ip:=127.0.0.1', '-p', 'device_ip:=127.0.0.2', '-p', 'port:=18889',
        '-p', 'scan_topic:=/test_lidar_scan', '-p', 'status_topic:=/test_lidar_status'],
        env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT)
    start = time.monotonic()
    boot = 7; stage = 0; next_stage = start+1.5; synced = False
    try:
        while time.monotonic()-start < 12:
            try:
                data, peer = sock.recvfrom(2048)
                if data[:4] == b'MLHI':
                    now = time.monotonic_ns()//1000
                    token = struct.unpack_from('<I', data, 4)[0]
                    sock.sendto(struct.pack('<4sIIQQ', b'MLSY', boot, token, now, now), peer)
                    synced = True
            except BlockingIOError:
                pass
            now = time.monotonic()
            if synced and now >= next_stage:
                stamp = time.monotonic_ns()//1000
                dest = ('127.0.0.1',18889)
                if stage == 0:
                    sock.sendto(b'MLST[]', dest)  # malformed status must not crash the node
                    p = [packet(b, boot, 8, stamp-100000, stamp) for b in parts]
                    bad = bytearray(p[0]); bad[-1] ^= 1
                    sock.sendto(bad, dest)
                    sock.sendto(p[1], dest); sock.sendto(p[1], dest); sock.sendto(p[0], dest)
                    stage = 1; next_stage = now+0.2
                elif stage == 1:
                    sock.sendto(packet(parts[0], boot, 9, stamp-100000, stamp), dest)
                    stage = 2; next_stage = now+0.6
                elif stage == 2:
                    for b in parts: sock.sendto(packet(b, boot, 10, stamp-100000, stamp), dest)
                    stage = 3; next_stage = now+0.2
                elif stage == 3:
                    boot = 99; synced = False; stage = 4
                elif stage == 4:
                    for b in reversed(sparse_parts): sock.sendto(packet(b, boot, 1, stamp-100000, stamp), dest)
                    stage = 5; next_stage = now+0.2
                elif stage == 5:
                    sock.sendto(directional_packet(boot, 2, stamp), dest)
                    stage = 6; next_stage = now+1
            rclpy.spin_once(node, timeout_sec=0.005)
            if len(scans) >= 4: break
            if child.poll() is not None: raise RuntimeError(Path(log.name).read_text())
        assert len(scans) == 4, (len(scans), stage, Path(log.name).read_text())
        stamps = []
        for index, scan in enumerate(scans):
            assert scan.header.frame_id == 'laser_link'
            assert len(scan.ranges) == 720 and len(scan.intensities) == 0
            if index < 3:
                assert scan.ranges[0] == 1.0 and math.isinf(scan.ranges[1])
            assert scan.time_increment == 0.0 and abs(scan.scan_time-0.144) < 1e-6
            assert scan.angle_min == 0 and scan.angle_increment > 0
            assert abs(scan.angle_max-scan.angle_increment*719) < 1e-6
            stamps.append(scan.header.stamp.sec*1000000000+scan.header.stamp.nanosec)
        assert stamps == sorted(stamps)
        check_mount(scans[-1])
        print(json.dumps(dict(result='PASS', messages=len(scans), bins=720,
              exercised=['native C++ wire -> actual ROS LaserScan', 'CRC rejection',
                         'reordered duplicate fragments', 'missing fragment timeout',
                         'board reboot and clock resynchronization',
                         'downward laser Z, rear-left zero ray and asymmetric body-frame points'])))
    finally:
        child.send_signal(signal.SIGINT)
        try: child.wait(timeout=5)
        except subprocess.TimeoutExpired: child.kill(); child.wait()
        sock.close(); log.close(); node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
