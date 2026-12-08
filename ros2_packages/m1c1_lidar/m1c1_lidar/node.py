"""Receive compact full revolutions and publish sensor_msgs/msg/LaserScan."""
import json
import math
import socket
import time
from collections import Counter

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .clearing import gap_clearing_ranges
from .protocol import ClockSync, Reassembler, decode


class LidarNode(Node):
    def __init__(self):
        super().__init__('m1c1_lidar')
        self.declare_parameter('device_ip', '')
        self.declare_parameter('bind_ip', '0.0.0.0')
        self.declare_parameter('port', 8889)
        self.declare_parameter('frame_id', 'laser_link')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('status_topic', '/lidar/status')
        self.declare_parameter('scan_timeout', 0.35)
        self.declare_parameter('max_sync_rtt_ms', 80.0)
        self.declare_parameter('max_scan_age_ms', 500.0)
        self.device_ip = self.get_parameter('device_ip').value
        self.auto_discovery = not self.device_ip
        self.port = self.get_parameter('port').value
        self.frame_id = self.get_parameter('frame_id').value
        self.sync = ClockSync()
        self.assembly = Reassembler(self.get_parameter('scan_timeout').value)
        self.stats = Counter()
        self.device_status = {}
        self.last_rx = self.last_scan = time.monotonic()
        self.last_stamp = None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            self.sock.bind((self.get_parameter('bind_ip').value, self.port))
            self.sock.setblocking(False)
        except Exception:
            self.sock.close()
            raise
        scan_topic = self.get_parameter('scan_topic').value
        self.pub = self.create_publisher(LaserScan, scan_topic, qos_profile_sensor_data)
        self.clearing_pub = self.create_publisher(
            LaserScan, f'{scan_topic}/gap_clearing', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, self.get_parameter('status_topic').value, 5)
        self.create_timer(0.005, self.receive)
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'UDP :{self.port}, device {self.device_ip or "auto discovery"}, '
                               f'{self.frame_id} -> {self.get_parameter("scan_topic").value}')
        self.get_logger().info('Rebinned scans use time_increment=0; per-ray deskew is unavailable.')
        self.tick()

    def tick(self):
        now_ns = time.monotonic_ns()
        target = self.device_ip or '255.255.255.255'
        try:
            self.sock.sendto(self.sync.request(now_ns), (target, self.port))
        except OSError as e:
            self.stats['send_errors'] += 1
            self.get_logger().warning(f'UDP subscription failed: {e}', throttle_duration_sec=5.0)
        self.assembly.expire(now_ns/1e9)
        best = self.sync.best(now_ns)
        msg = String()
        msg.data = json.dumps(dict(device=self.device_status, host=dict(self.stats),
                                  reassembly=dict(self.assembly.stats),
                                  sync_rtt_ms=best[1]/1e6 if best else None,
                                  scan_age_s=time.monotonic()-self.last_scan), ensure_ascii=False)
        self.status_pub.publish(msg)
        grace = 15.0 if not self.stats['published'] else 3.0
        if time.monotonic()-self.last_scan > grace:
            self.get_logger().warning('No complete synchronized scan; check /lidar/status, '
                                       'hotspot and UART jumpers.', throttle_duration_sec=5.0)

    def receive(self):
        # Drain promptly, but bound callback work so ROS timers remain responsive.
        deadline = time.monotonic()+0.004
        for _ in range(128):
            if time.monotonic() > deadline:
                break
            try:
                data, address = self.sock.recvfrom(2048)
            except BlockingIOError:
                break
            except OSError:
                self.stats['receive_errors'] += 1
                break
            now_ns = time.monotonic_ns()
            if data[:4] not in (b'MLSC', b'MLST', b'MLSY'):
                continue
            if address[1] != self.port:
                continue
            if self.device_ip and address[0] != self.device_ip:
                if not (self.auto_discovery and data[:4] == b'MLST' and
                        time.monotonic()-self.last_rx > 3.0):
                    continue
                self.device_ip = ''
            self.stats['datagrams'] += 1
            self.stats['bytes'] += len(data)
            self.last_rx = now_ns/1e9
            if data[:4] == b'MLSY':
                if self.sync.response(data, now_ns):
                    if self.assembly.boot != self.sync.boot:
                        self.assembly.reset(self.sync.boot)
                        self.last_stamp = None
                    if not self.device_ip:
                        self.device_ip = address[0]
                continue
            if data[:4] == b'MLST':
                try:
                    status = json.loads(data[4:])
                    if not isinstance(status, dict) or status.get('firmware') != 'm1c1-udp-1':
                        raise ValueError('unrecognized device status')
                    self.device_status = status
                    if not self.device_ip and self.device_status.get('firmware') == 'm1c1-udp-1':
                        self.device_ip = address[0]
                        self.get_logger().info(f'Discovered lidar at {self.device_ip}')
                except (UnicodeError, ValueError):
                    self.stats['invalid_status'] += 1
                continue
            if data[:4] != b'MLSC':
                continue
            try:
                chunk = decode(data)
            except ValueError:
                self.stats['invalid_scan_packets'] += 1
                continue
            if self.sync.boot != chunk.boot:
                self.stats['waiting_for_sync'] += 1
                continue
            scan = self.assembly.add(chunk, now_ns/1e9)
            if scan is not None:
                self.publish_scan(scan)

    def publish_scan(self, scan):
        now_mono = time.monotonic_ns()
        best = self.sync.best(now_mono)
        if best is None or best[1]/1e6 > self.get_parameter('max_sync_rtt_ms').value:
            self.stats['unsynchronized'] += 1
            return
        ray_mono = self.sync.to_host_ns(scan.header.ray0_us, now_mono)
        age = now_mono-ray_mono
        if age < -10000000 or age/1e6 > self.get_parameter('max_scan_age_ms').value:
            self.stats['stale'] += 1
            return
        stamp = self.get_clock().now().nanoseconds-age
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.stats['nonmonotonic_stamp'] += 1
            return
        msg = LaserScan()
        msg.header.frame_id = self.frame_id
        msg.header.stamp.sec = stamp//1000000000
        msg.header.stamp.nanosec = stamp%1000000000
        msg.angle_min = 0.0
        msg.angle_increment = 2*math.pi/scan.header.bins
        msg.angle_max = msg.angle_increment*(scan.header.bins-1)
        # Angular rebinning changes acquisition order and sample spacing. Assigning
        # scan_time/N would invent ray times (especially after clockwise reversal).
        msg.time_increment = 0.0
        msg.scan_time = scan.header.period_us/1e6
        msg.range_min = scan.header.min_mm/1000.0
        msg.range_max = scan.header.max_mm/1000.0
        # Firmware wire bins negate the manufacturer's clockwise angle. laser_link
        # now follows the sensor axes (+Z down), so restore the sensor angle sign.
        # Keep bin zero fixed; angle_increment remains positive about local +Z.
        msg.ranges = scan.ranges[:1] + scan.ranges[:0:-1]
        msg.intensities = []
        self.pub.publish(msg)
        if self.clearing_pub.get_subscription_count():
            msg.ranges = gap_clearing_ranges(msg.ranges, msg.angle_increment,
                                             msg.range_min, msg.range_max)
            self.clearing_pub.publish(msg)
        self.last_stamp = stamp
        self.last_scan = time.monotonic()
        self.stats['published'] += 1

    def destroy_node(self):
        self.sock.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LidarNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
