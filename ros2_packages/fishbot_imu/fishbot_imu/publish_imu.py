from collections import deque
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray


MAX_BATCH_ROWS = 10
VALUES_PER_ROW = 5
NANOSECONDS_PER_SECOND = 1_000_000_000
MAX_INTEGRATION_GAP_NS = 50_000_000


class ImuPublisher(Node):
    def __init__(self):
        super().__init__('fishbot_imu')
        self.frame = self.declare_parameter('frame_id', 'imu_link').value
        self.last_stamp_ns = 0
        self.last_z_rad_s = 0.0
        self.yaw_rad = 0.0
        self.pending = deque(maxlen=50)
        self.publisher = self.create_publisher(Imu, '/imu', qos_profile_sensor_data)
        batch_qos = QoSProfile(depth=16, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = self.create_subscription(
            Float64MultiArray, '/fishbot/_imu_samples', self.receive_batch, batch_qos)
        # Pace remaining rows in larger batches to fit the default sensor QoS queue.
        self.timer = self.create_timer(0.005, self.publish_samples)

    def receive_batch(self, batch):
        values = batch.data
        if (not values or len(values) > MAX_BATCH_ROWS * VALUES_PER_ROW
                or len(values) % VALUES_PER_ROW or not all(map(math.isfinite, values))):
            self.get_logger().warning('Discarded an invalid IMU batch.', throttle_duration_sec=5.0)
            return
        publish_immediately = not self.pending
        for i in range(0, len(values), VALUES_PER_ROW):
            sec, nanosec, x, y, z = values[i:i + VALUES_PER_ROW]
            if (not 0 <= sec <= 2**31 - 1 or not sec.is_integer()
                    or not 0 <= nanosec < NANOSECONDS_PER_SECOND or not nanosec.is_integer()):
                self.get_logger().warning('Discarded an invalid IMU timestamp.', throttle_duration_sec=5.0)
                continue
            stamp_ns = int(sec) * NANOSECONDS_PER_SECOND + int(nanosec)
            if stamp_ns <= self.last_stamp_ns:
                continue
            self.integrate_yaw(stamp_ns, z)
            sample = Imu()
            sample.header.frame_id = self.frame
            sample.header.stamp.sec = int(sec)
            sample.header.stamp.nanosec = int(nanosec)
            sample.angular_velocity.x, sample.angular_velocity.y, sample.angular_velocity.z = x, y, z
            sample.orientation.x = sample.orientation.y = 0.0
            sample.orientation.z = math.sin(self.yaw_rad / 2)
            sample.orientation.w = math.cos(self.yaw_rad / 2)
            sample.linear_acceleration_covariance[0] = -1.0
            self.pending.append(sample)
        if publish_immediately:
            self.publish_samples()

    def integrate_yaw(self, stamp_ns, z_rad_s):
        if self.last_stamp_ns:
            interval_ns = stamp_ns - self.last_stamp_ns
            if interval_ns <= MAX_INTEGRATION_GAP_NS:
                dt = interval_ns / NANOSECONDS_PER_SECOND
                self.yaw_rad += (self.last_z_rad_s + z_rad_s) * dt / 2
            else:
                self.get_logger().warning(
                    f'Yaw integration skipped a {interval_ns / 1e6:.1f} ms IMU gap.',
                    throttle_duration_sec=5.0)
        self.last_stamp_ns = stamp_ns
        self.last_z_rad_s = z_rad_s

    def publish_samples(self):
        for _ in range(min(2, len(self.pending))):
            self.publisher.publish(self.pending.popleft())


def main(args=None):
    rclpy.init(args=args)
    node = ImuPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
