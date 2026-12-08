"""Collect a single supervised wall-corner turn into a ROS bag."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import signal
from time import monotonic

from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rclpy.signals import SignalHandlerOptions
import rosbag2_py

from .yaw_corner import LASER_FRAME, stable_corner
from .yaw_fit import TOPICS, sensor_series
from .yaw_model import ODOM_MODES, stamp_ns, verify_stationary_source

MOTION_LIMIT_RAD = math.radians(75)
PRE_ROLL_S = 1.85
POST_ROLL_S = 2.1
COMMAND_PERIOD_S = 0.05
MAX_CAPTURE_LAG_NS = 450_000_000
ROTATION_CLEARANCE_M = 0.24


class TurnCapture(Node):
    def __init__(self):
        super().__init__('fishbot_yaw_trial')
        self.recent = {topic: deque() for topic in TOPICS if topic != '/cmd_vel'}
        self.writer = None
        self.command = None
        self.interrupted = False
        self.imu_previous = None
        self.imu_turn = 0.0
        for topic in self.recent:
            self.create_subscription(TOPICS[topic], topic, self.callback(topic), qos_profile_sensor_data)

    def callback(self, topic):
        def receive(message):
            received = self.get_clock().now().nanoseconds
            self.record(topic, message, received)
            stamp = stamp_ns(message)
            if not -60_000_000 <= received - stamp <= MAX_CAPTURE_LAG_NS:
                return
            if topic == '/odom' and (message.child_frame_id != 'base_footprint'
                                     or not math.isfinite(message.twist.twist.angular.z)
                                     or not math.isfinite(message.twist.twist.linear.x)):
                return
            if topic == '/imu' and (message.header.frame_id != 'imu_link'
                                    or not math.isfinite(message.angular_velocity.z)):
                return
            if topic == '/scan' and (message.header.frame_id != LASER_FRAME
                                     or message.scan_time <= 0 or not message.ranges):
                return
            rows = self.recent[topic]
            rows.append((received, message))
            while rows[0][0] < received - 1_700_000_000:
                rows.popleft()
            if topic != '/imu' or self.imu_previous is None:
                return
            previous_stamp, previous_rate = self.imu_previous
            rate = message.angular_velocity.z
            if stamp > previous_stamp:
                if stamp - previous_stamp > 150_000_000:
                    self.imu_turn = math.inf
                else:
                    self.imu_turn += (rate + previous_rate) * (stamp - previous_stamp) * 0.5e-9
                self.imu_previous = stamp, rate
        return receive

    def record(self, topic, message, now):
        if self.writer is not None:
            self.writer.write(topic, serialize_message(message), now)

    def begin_bag(self, path):
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        try:
            for topic, msg in TOPICS.items():
                writer.create_topic(rosbag2_py.TopicMetadata(
                    name=topic, type=f'{msg.__module__.split(".")[0]}/msg/{msg.__name__}',
                    serialization_format='cdr'))
        except Exception:
            writer.close()
            raise
        self.writer = writer

    def close_bag(self):
        if self.writer is not None:
            writer, self.writer = self.writer, None
            writer.close()

    def spin_for(self, seconds):
        deadline = monotonic() + seconds
        while monotonic() < deadline and not self.interrupted:
            rclpy.spin_once(self, timeout_sec=min(0.025, max(0, deadline - monotonic())))
        if self.interrupted:
            raise KeyboardInterrupt

    def require_health(self):
        now = self.get_clock().now().nanoseconds
        freshness = {'/odom': 260_000_000, '/imu': 170_000_000, '/scan': 400_000_000}
        for topic, limit in freshness.items():
            rows = self.recent[topic]
            if (not rows or now - rows[-1][0] > limit
                    or now - stamp_ns(rows[-1][1]) > limit or self.count_publishers(topic) != 1):
                raise ValueError(f'{topic} 需有单一发布者和新鲜数据。')
        odom_publishers = self.get_publishers_info_by_topic('/odom')
        controllers = self.get_subscriptions_info_by_topic('/cmd_vel')
        if not all(len(endpoints) == 1 and endpoints[0].node_name == 'fishbot'
                   and endpoints[0].node_namespace == '/' for endpoints in (odom_publishers, controllers)):
            raise ValueError('需要主控 /fishbot 直接发布 /odom 并接收 /cmd_vel。')
        publishers = self.get_publishers_info_by_topic('/cmd_vel')
        expected = [self.get_name()] if self.command is not None else []
        if [endpoint.node_name for endpoint in publishers] != expected:
            raise ValueError('/cmd_vel 上存在其他发布者，或实验发布者尚未连通。')

    def check_stationary(self, mode):
        self.require_health()
        linear = [abs(msg.twist.twist.linear.x) for _, msg in self.recent['/odom']]
        if np.quantile(linear, 0.9) > 0.015:
            raise ValueError('静止窗口仍有前进速度，请等待小车停稳。')
        odom, imu = sensor_series(self.recent)
        ratio = verify_stationary_source(odom, imu, mode)
        corner, quality = stable_corner([msg for _, msg in self.recent['/scan']])
        distances = ', '.join(f'{distance:.2f}' for distance in corner.position)
        print(f'静止检查通过。/odom 来源 {mode}，RMS 比 {ratio:.3f}，'
              f'有效墙角帧 {quality["valid_scans"]}/{quality["total_scans"]}，'
              f'墙角坐标 ({distances}) m。', flush=True)

    def wait_ready(self, mode):
        deadline = monotonic() + 15
        while True:
            self.spin_for(PRE_ROLL_S)
            try:
                self.check_stationary(mode)
                return
            except ValueError as error:
                if monotonic() >= deadline:
                    raise ValueError(f'预检失败：{error}') from error

    def publish_command(self, rate):
        message = Twist()
        message.angular.z = rate
        self.command.publish(message)
        self.record('/cmd_vel', message, self.get_clock().now().nanoseconds)

    def stop_motion(self):
        self.imu_previous = None
        # Publish even if a failed bag write interrupted the motion loop.
        zero = Twist()
        error = None
        for _ in range(6):
            self.command.publish(zero)
            try:
                self.record('/cmd_vel', zero, self.get_clock().now().nanoseconds)
                deadline = monotonic() + COMMAND_PERIOD_S
                while monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=max(0, deadline - monotonic()))
            except (RuntimeError, OSError) as exc:
                error = exc
        if error is not None:
            raise error

    def wait_motion_ready(self):
        # Fitting the walls can leave callbacks queued. Drain them and require
        # a fresh, continuous gyro segment immediately before the first command.
        deadline = monotonic() + 3
        while monotonic() < deadline:
            self.spin_for(0.18)
            self.require_health()
            stamps = np.array([stamp_ns(msg) for _, msg in self.recent['/imu']])
            recent = stamps[stamps > stamps[-1] - 240_000_000]
            age = self.get_clock().now().nanoseconds - recent[-1]
            if len(recent) >= 12 and age < 85_000_000 and np.max(np.diff(recent)) <= 55_000_000:
                self.require_rotation_clearance()
                return
        raise ValueError('试转前未取得连续的 IMU 数据，未开始旋转。')

    def require_rotation_clearance(self):
        scan = self.recent['/scan'][-1][1]
        ranges = np.asarray(scan.ranges)
        if np.count_nonzero((ranges >= scan.range_min) & (ranges < ROTATION_CLEARANCE_M)) >= 2:
            raise ValueError(f'雷达在 {ROTATION_CLEARANCE_M:.2f} m 内检测到物体，已停止试转。')

    def turn(self, rate, duration, until_angle):
        _, imu = self.recent['/imu'][-1]
        self.imu_previous = stamp_ns(imu), imu.angular_velocity.z
        self.imu_turn = 0.0
        deadline = monotonic() + duration
        try:
            while monotonic() < deadline:
                if self.interrupted:
                    raise KeyboardInterrupt
                self.require_health()
                self.require_rotation_clearance()
                if not math.isfinite(self.imu_turn):
                    raise ValueError('IMU 采样中断，已终止旋转。')
                if abs(self.imu_turn) >= MOTION_LIMIT_RAD:
                    raise ValueError('IMU 超过 75° 行程上限，已终止旋转。')
                if until_angle is not None and self.imu_turn * math.copysign(1, rate) >= until_angle:
                    return 'imu_target'
                self.publish_command(rate)
                self.spin_for(min(COMMAND_PERIOD_S, max(0, deadline - monotonic())))
        finally:
            self.stop_motion()
        return 'time_limit'


def collect(node, args, duration):
    manifest = {'phase': args.phase, 'odom_mode': args.odom_mode, 'status': 'incomplete',
                'rate_rad_s': args.rate, 'duration_s': duration, 'nominal_angle_deg': args.angle,
                'imu_stop_target_deg': args.until_angle}
    node.wait_ready(args.odom_mode)
    args.trial.mkdir(parents=True, exist_ok=False)
    metadata = args.trial / 'trial.json'
    metadata.write_text(json.dumps(manifest, indent=2) + '\n')
    try:
        node.begin_bag(args.trial / 'bag')
        node.command = node.create_publisher(Twist, '/cmd_vel', qos_profile_sensor_data)
        node.spin_for(PRE_ROLL_S)
        node.check_stationary(args.odom_mode)
        node.wait_motion_ready()
        print(f'开始单次旋转，{args.rate:+.2f} rad/s，最多 {duration:.2f} s。', flush=True)
        until_angle = math.radians(args.until_angle) if args.until_angle is not None else None
        manifest['stop_reason'] = node.turn(args.rate, duration, until_angle)
        node.spin_for(POST_ROLL_S)
        node.check_stationary(args.odom_mode)
        node.close_bag()
        manifest['status'] = 'complete'
    finally:
        node.close_bag()
        metadata.write_text(json.dumps(manifest, indent=2) + '\n')
    print(f'试次已保存到 {args.trial}', flush=True)


def main():
    parser = argparse.ArgumentParser(description='预检或录制单次原地旋转。')
    subparsers = parser.add_subparsers(dest='action', required=True)
    subparsers.add_parser('check', help='只读静止预检')
    turning = subparsers.add_parser('turn', help='发送限时旋转并记录')
    turning.add_argument('trial', type=Path)
    turning.add_argument('--phase', choices=('train', 'verify'), required=True)
    turning.add_argument('--rate', type=float, required=True)
    limits = turning.add_mutually_exclusive_group()
    limits.add_argument('--angle', type=float, default=45,
                        help='指令速度乘时长对应的名义角度，范围 25–65°')
    limits.add_argument('--until-angle', type=float,
                        help='延长恒速段，达到 IMU 转角目标或 3.35 秒即停止，范围 25–65°')
    for sub in subparsers.choices.values():
        sub.add_argument('--odom-mode', choices=ODOM_MODES, default='encoder')
    args = parser.parse_args()
    if args.action == 'turn':
        angle = args.until_angle if args.until_angle is not None else args.angle
        if not (0.35 <= abs(args.rate) <= 1.2 and 25 <= angle <= 65):
            turning.error('角速度绝对值需要在 0.35–1.2 rad/s，角度需要在 25–65°。')
        if args.until_angle is None:
            duration = math.radians(args.angle) / abs(args.rate)
        else:
            duration = 3.35
            args.angle = None
        if duration > 3.35:
            turning.error('名义旋转时长不能超过 3.35 s。')
        if args.trial.exists():
            turning.error(f'试次路径已存在：{args.trial}')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = TurnCapture()

    def interrupt(*_):
        node.interrupted = True

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupt)
    try:
        if args.action == 'check':
            node.wait_ready(args.odom_mode)
        else:
            collect(node, args, duration)
    except KeyboardInterrupt:
        parser.exit(130, '实验中断。\n')
    except (ValueError, OSError, RuntimeError) as error:
        parser.exit(1, f'{error}\n')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
