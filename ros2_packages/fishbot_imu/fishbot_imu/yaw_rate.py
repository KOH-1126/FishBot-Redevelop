"""Publish host-fused angular velocity at the encoder/odometry sample time."""
from collections import deque
import json
import math
from pathlib import Path
from time import monotonic

from geometry_msgs.msg import TwistStamped
import numpy as np
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .yaw_model import (
    ENCODER_INTERVALS, ODOM_MODES, PAIR_MAX_AGE_NS, RATE_METHODS, SAMPLE_RATES,
    Weights, encoder_rate, interval_rates, odom_yaw, stamp_ns,
)


class YawRate(Node):
    def __init__(self):
        super().__init__('fishbot_yaw_rate')
        self.mode = self.declare_parameter('odom_mode', 'encoder').value
        if self.mode not in ODOM_MODES:
            raise ValueError(f'未知 /odom 来源 {self.mode!r}。')
        configured_method = self.declare_parameter('rate_method', '').value
        report_path = self.declare_parameter('fit_report', '').value
        if report_path:
            report = json.loads(Path(report_path).read_text())
            if report['source'] != self.mode or report['speed_input'] != 'abs(omega_imu)':
                raise ValueError('拟合报告的输入来源与节点配置不一致。')
            method = report.get('rate_method', SAMPLE_RATES)
            if configured_method and configured_method != method:
                raise ValueError('拟合报告与在线节点的角速度配对方法不一致。')
            self.weights = Weights(**report['adaptive_parameters'])
        else:
            method = configured_method or (ENCODER_INTERVALS if self.mode == 'encoder' else SAMPLE_RATES)
            self.weights = Weights(
                self.declare_parameter('alpha_min', 0.0).value,
                self.declare_parameter('alpha_max', 0.95).value,
                self.declare_parameter('omega0_rad_s', 0.4).value,
            )
        if method not in RATE_METHODS or (method == ENCODER_INTERVALS and self.mode != 'encoder'):
            raise ValueError('姿态增量平均需要模式 0 的纯编码器 /odom。')
        self.rate_method = method
        self.imu = deque(maxlen=128)
        self.odom = deque(maxlen=16)
        self.last_odom_stamp = 0
        self.previous_angle = None
        self.publisher = self.create_publisher(TwistStamped, '/fishbot/yaw_rate',
                                               qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.receive_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.receive_odom, qos_profile_sensor_data)
        self.create_timer(0.02, self.publish_ready)
        self.get_logger().info(f'/fishbot/yaw_rate | {self.mode} | {self.rate_method} | {self.weights}')

    def receive_imu(self, imu):
        stamp, rate = stamp_ns(imu), imu.angular_velocity.z
        if (imu.header.frame_id == 'imu_link' and stamp > 0 and math.isfinite(rate)
                and (not self.imu or stamp > self.imu[-1][0])):
            self.imu.append((stamp, rate))
            self.publish_ready()

    def receive_odom(self, odom):
        stamp = stamp_ns(odom)
        if odom.child_frame_id != 'base_footprint' or stamp <= self.last_odom_stamp:
            return
        if self.rate_method == ENCODER_INTERVALS:
            yaw = odom_yaw(odom)
            if yaw is None:
                self.previous_angle = None
                return
            previous = self.previous_angle
            self.previous_angle = (stamp, yaw)
            if previous is None:
                self.last_odom_stamp = stamp
                return
            measurement = previous, self.previous_angle
        else:
            measurement = odom.twist.twist.angular.z
            if not math.isfinite(measurement):
                return
        self.last_odom_stamp = stamp
        self.odom.append((stamp, odom.header.stamp, measurement, monotonic()))
        self.publish_ready()

    def publish_ready(self):
        while self.odom:
            stamp, ros_stamp, measurement, received = self.odom[0]
            if (not self.imu or self.imu[-1][0] < stamp) and monotonic() - received < 0.15:
                return
            self.odom.popleft()
            now = self.get_clock().now().nanoseconds
            if (not self.imu or self.imu[-1][0] < stamp
                    or not -60_000_000 <= now - stamp <= 450_000_000
                    or self.count_publishers('/odom') != 1 or self.count_publishers('/imu') != 1):
                self.warn_unpaired()
                continue
            rates = self.match_rates(stamp, measurement)
            if rates is None:
                self.warn_unpaired()
                continue
            result = TwistStamped()
            result.header.stamp = ros_stamp
            result.header.frame_id = 'base_footprint'
            result.twist.angular.z = float(self.weights.fuse(*rates))
            self.publisher.publish(result)

    def match_rates(self, stamp, measurement):
        if self.rate_method == ENCODER_INTERVALS:
            odom_stamp, yaw = map(np.asarray, zip(*measurement))
            gyro_stamp, gyro = map(np.asarray, zip(*self.imu))
            _, _, encoder, imu = interval_rates(odom_stamp, yaw, gyro_stamp, gyro)
            return (encoder[0], imu[0]) if len(encoder) else None
        prior = next(((t, z) for t, z in reversed(self.imu) if t <= stamp), None)
        if prior is None or stamp - prior[0] > PAIR_MAX_AGE_NS:
            return None
        gyro = prior[1]
        return encoder_rate(measurement, gyro, self.mode), gyro

    def warn_unpaired(self):
        self.get_logger().warning('传感器样本失配或过期，本次不发布航向角速度。',
                                  throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YawRate()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise SystemExit(str(error)) from error
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
