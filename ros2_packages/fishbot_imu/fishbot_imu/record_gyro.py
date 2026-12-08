import csv
from datetime import datetime
import math
from pathlib import Path
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .gyro import CSV_HEADER, STREAM_TIMEOUT_S, GyroStream, subtract_bias


class GyroRecorder(Node):
    def __init__(self):
        super().__init__('record_gyro')
        self.stream = None
        self.csv_file = None
        self.finished = False
        self.error = None

    def start(self):
        port = self.declare_parameter('port', '/dev/ttyUSB0').value
        output_root = Path(self.declare_parameter('output_dir', 'data/imu').value).expanduser()
        self.warmup_s = self.declare_parameter('warmup_s', 300.0).value
        self.duration_s = self.declare_parameter('duration_s', 60.0).value
        self.trials = self.declare_parameter('trials', 3).value
        self.gap_s = self.declare_parameter('gap_s', 2.0).value
        self.frame_id = self.declare_parameter('frame_id', 'imu_sensor').value
        if (not math.isfinite(self.duration_s) or self.duration_s <= 0
                or not math.isfinite(self.warmup_s) or self.warmup_s < 0
                or not math.isfinite(self.gap_s) or self.gap_s < 0 or self.trials < 1):
            raise ValueError('Set a positive duration and trial count and nonnegative warmup and gap.')

        self.stream = GyroStream(port)
        self.last_received = time.monotonic()
        self.last_timestamp = None
        self.next_start = None
        self.completed_trials = 0
        self.max_gap = 0.0

        self.session_dir = output_root / datetime.now().strftime('step5_%Y%m%d_%H%M%S_%f')
        self.publisher = self.create_publisher(Imu, 'imu/data_raw', qos_profile_sensor_data)
        self.corrected_publisher = self.create_publisher(
            Imu, 'imu/data_bias_corrected', qos_profile_sensor_data)
        self.timer = self.create_timer(0.005, self.poll_serial)
        self.get_logger().info(f'Reading {port} at 115200 baud. Output: {self.session_dir.resolve()}')

    def poll_serial(self):
        try:
            for sample in self.stream.read():
                self.handle_sample(*sample)
                if self.finished:
                    return
            if time.monotonic() - self.last_received > STREAM_TIMEOUT_S:
                raise ValueError(f'No valid firmware data for {STREAM_TIMEOUT_S:g} seconds.')
        except (OSError, ValueError) as error:
            self.error = str(error)
            self.finished = True

    def handle_sample(self, timestamp, rates, row):
        self.last_received = time.monotonic()
        if self.last_timestamp is None:
            self.next_start = timestamp + self.warmup_s
            if self.warmup_s:
                self.get_logger().info(f'First sample received. Warming up for {self.warmup_s:g} s.')
        elif timestamp <= self.last_timestamp:
            raise ValueError('ESP32 timestamps stopped increasing. Check for a board reset.')

        if self.csv_file is None and timestamp >= self.next_start:
            self.start_trial(timestamp)
        if self.csv_file is not None:
            if self.samples:
                self.max_gap = max(self.max_gap, timestamp - self.last_timestamp)
            self.writer.writerow(row)
            self.samples += 1
            elapsed = timestamp - self.trial_start
            if elapsed >= self.duration_s:
                self.finish_trial(timestamp, elapsed)
        self.last_timestamp = timestamp

        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        message.orientation_covariance[0] = -1.0
        message.linear_acceleration_covariance[0] = -1.0
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = rates
        self.publisher.publish(message)
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = subtract_bias(rates)
        self.corrected_publisher.publish(message)

    def start_trial(self, timestamp):
        if self.completed_trials == 0:
            self.session_dir.mkdir(parents=True)
        trial_number = self.completed_trials + 1
        self.path = self.session_dir / f'static_{trial_number:02d}.csv'
        self.partial_path = self.path.with_suffix('.csv.part')
        self.csv_file = self.partial_path.open('x', newline='', encoding='ascii')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(CSV_HEADER)
        self.trial_start = timestamp
        self.samples = 0
        self.max_gap = 0.0
        self.get_logger().info(f'Recording trial {trial_number}/{self.trials} for {self.duration_s:g} s.')

    def finish_trial(self, timestamp, elapsed):
        self.csv_file.close()
        self.csv_file = None
        self.partial_path.rename(self.path)
        self.get_logger().info(
            f'Saved {self.path.name}: {self.samples} samples, {elapsed:.3f} s, '
            f'{(self.samples - 1) / elapsed:.2f} Hz, max gap {1000 * self.max_gap:.3f} ms.'
        )
        self.completed_trials += 1
        self.finished = self.completed_trials == self.trials
        self.next_start = timestamp + self.gap_s

    def close(self):
        if self.csv_file is not None:
            self.csv_file.close()
            self.get_logger().warning(f'Incomplete trial retained at {self.partial_path}.')
        if self.stream is not None:
            self.stream.close()


def main(args=None):
    rclpy.init(args=args)
    node = GyroRecorder()
    try:
        node.start()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node)
        if node.error:
            node.get_logger().error(node.error)
        return 0 if node.finished and node.error is None else 1
    except (OSError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
