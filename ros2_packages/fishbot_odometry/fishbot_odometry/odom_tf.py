"""Relay stamped odometry poses to TF without redefining the odometry origin."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class OdomTfPublisher(Node):
    def __init__(self, **kwargs):
        super().__init__('fishbot_odom_tf', **kwargs)
        topic = self.declare_parameter('odom_topic', '/odom').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        for frame in (self.odom_frame, self.base_frame):
            if not isinstance(frame, str) or not frame or frame.startswith('/') or any(
                    character.isspace() for character in frame):
                raise ValueError('TF frame names must be nonempty, without leading / or whitespace')
        if self.odom_frame == self.base_frame:
            raise ValueError('odom_frame and base_frame must differ')
        self.last_stamp_ns = None
        self.broadcaster = TransformBroadcaster(self)
        # Best effort accepts both the firmware's reliable publisher and sensor QoS sources.
        self.subscription = self.create_subscription(
            Odometry, topic, self.on_odometry, qos_profile_sensor_data)
        self.get_logger().info(
            f'Waiting for {topic}: {self.odom_frame} -> {self.base_frame}')

    def on_odometry(self, msg):
        if msg.header.frame_id != self.odom_frame or msg.child_frame_id != self.base_frame:
            self.get_logger().warning(
                f'Ignoring odometry frames {msg.header.frame_id!r} -> {msg.child_frame_id!r}; '
                f'expected {self.odom_frame!r} -> {self.base_frame!r}', throttle_duration_sec=5.0)
            return
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if (stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000 or stamp_ns <= 0
                or (self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns)):
            self.get_logger().warning(
                'Ignoring zero, invalid, duplicate or decreasing odometry timestamp',
                throttle_duration_sec=5.0)
            return
        pose = msg.pose.pose
        p, q = pose.position, pose.orientation
        if (not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                or abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) > 1e-3):
            self.get_logger().warning(
                'Ignoring non-finite pose or non-unit quaternion', throttle_duration_sec=5.0)
            return
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = p.x
        transform.transform.translation.y = p.y
        transform.transform.translation.z = p.z
        transform.transform.rotation = q
        self.broadcaster.sendTransform(transform)
        self.last_stamp_ns = stamp_ns


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = OdomTfPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
