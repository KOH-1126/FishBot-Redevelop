"""Exercise the real DDS subscription and dynamic TF broadcaster on an isolated domain."""

import copy
import math
import os
import time

import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

from fishbot_odometry.odom_tf import OdomTfPublisher


def spin_until(executor, condition, timeout=3.0):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
    assert condition(), 'Timed out waiting for DDS communication'


@pytest.fixture
def bridge():
    context = Context()
    rclpy.init(context=context, domain_id=100 + os.getpid() % 100)
    node = OdomTfPublisher(context=context)
    peer = Node('odom_tf_test_peer', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    executor.add_node(peer)
    received = []
    subscription = peer.create_subscription(
        TFMessage, '/tf', lambda msg: received.extend(msg.transforms), 10)
    publisher = peer.create_publisher(Odometry, '/odom', 10)
    try:
        spin_until(executor, lambda: publisher.get_subscription_count() == 1
                   and peer.count_publishers('/tf') == 1
                   and node.broadcaster.pub_tf.get_subscription_count() == 1)
        yield node, peer, executor, publisher, received
    finally:
        executor.shutdown()
        peer.destroy_subscription(subscription)
        peer.destroy_node()
        node.destroy_node()
        context.shutdown()


def odometry():
    msg = Odometry()
    msg.header.frame_id = 'odom'
    msg.child_frame_id = 'base_footprint'
    # Deliberately old: the relay must preserve sample time, not use receipt time.
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456789
    msg.pose.pose.orientation.w = 1.0
    return msg


def test_initial_identity_then_motion_preserves_sample_time(bridge):
    _, _, executor, publisher, received = bridge
    # No invented transform while the first odometry sample is unavailable.
    executor.spin_once(timeout_sec=0.1)
    assert received == []
    msg = odometry()
    publisher.publish(msg)
    spin_until(executor, lambda: len(received) == 1)
    assert received[0].transform.translation.x == 0.0
    assert received[0].transform.rotation.w == 1.0
    msg.header.stamp.nanosec += 50_000_000
    msg.pose.pose.position.x = 1.2
    msg.pose.pose.position.y = -0.3
    msg.pose.pose.orientation.z = math.sin(0.4)
    msg.pose.pose.orientation.w = math.cos(0.4)
    publisher.publish(msg)
    spin_until(executor, lambda: len(received) == 2)
    transform = received[-1]
    assert transform.header == msg.header
    assert transform.child_frame_id == msg.child_frame_id
    assert transform.transform.translation.x == 1.2
    assert transform.transform.translation.y == -0.3
    assert transform.transform.rotation == msg.pose.pose.orientation
    # No timer refreshes the sample or fabricates a new timestamp after input stops.
    deadline = time.monotonic() + 0.15
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
    assert len(received) == 2


def test_late_start_does_not_rezero_and_accepts_best_effort(bridge):
    _, peer, executor, _, received = bridge
    publisher = peer.create_publisher(Odometry, '/odom', qos_profile_sensor_data)
    spin_until(executor, lambda: publisher.get_subscription_count() == 1)
    msg = odometry()
    msg.pose.pose.position.x = 2.5
    publisher.publish(msg)
    spin_until(executor, lambda: len(received) == 1)
    assert received[0].transform.translation.x == 2.5
    assert received[0].header.stamp == msg.header.stamp


@pytest.mark.parametrize('invalid', [
    'parent', 'child', 'zero_stamp', 'bad_nanoseconds', 'nan_position',
    'infinite_rotation', 'zero_quaternion', 'nonunit_quaternion',
])
def test_invalid_input_does_not_pollute_tf(bridge, invalid):
    node, _, executor, publisher, received = bridge
    msg = odometry()
    if invalid == 'parent':
        msg.header.frame_id = 'map'
    elif invalid == 'child':
        msg.child_frame_id = 'base_link'
    elif invalid == 'zero_stamp':
        msg.header.stamp.sec = msg.header.stamp.nanosec = 0
    elif invalid == 'bad_nanoseconds':
        msg.header.stamp.nanosec = 1_000_000_000
    elif invalid == 'nan_position':
        msg.pose.pose.position.x = math.nan
    elif invalid == 'infinite_rotation':
        msg.pose.pose.orientation.z = math.inf
    elif invalid == 'zero_quaternion':
        msg.pose.pose.orientation.w = 0.0
    elif invalid == 'nonunit_quaternion':
        msg.pose.pose.orientation.w = 2.0
    publisher.publish(msg)
    # A following valid sample is a DDS barrier and verifies recovery after rejection.
    good = odometry()
    good.header.stamp.sec -= 1
    publisher.publish(good)
    spin_until(executor, lambda: bool(received))
    assert len(received) == 1
    assert received[0].header == good.header
    assert node.last_stamp_ns == 122_000_456_789


def test_duplicate_and_decreasing_timestamps_are_skipped(bridge):
    _, _, executor, publisher, received = bridge
    msg = odometry()
    publisher.publish(msg)
    spin_until(executor, lambda: len(received) == 1)
    publisher.publish(msg)
    older = copy.deepcopy(msg)
    older.header.stamp.sec -= 1
    publisher.publish(older)
    msg.header.stamp.sec += 1
    publisher.publish(msg)
    spin_until(executor, lambda: len(received) == 2)
    assert received[-1].header.stamp.sec == 124


def test_custom_topic_and_frames(bridge):
    default, peer, executor, _, received = bridge
    custom = OdomTfPublisher(context=default.context, parameter_overrides=[
        Parameter('odom_topic', value='/test/wheel_odom'),
        Parameter('odom_frame', value='robot/odom'),
        Parameter('base_frame', value='robot/base_footprint'),
    ])
    executor.add_node(custom)
    publisher = peer.create_publisher(Odometry, '/test/wheel_odom', 10)
    try:
        spin_until(executor, lambda: publisher.get_subscription_count() == 1
                   and custom.broadcaster.pub_tf.get_subscription_count() == 1)
        msg = odometry()
        msg.header.frame_id = 'robot/odom'
        msg.child_frame_id = 'robot/base_footprint'
        publisher.publish(msg)
        spin_until(executor, lambda: len(received) == 1)
        assert received[0].header == msg.header
        assert received[0].child_frame_id == msg.child_frame_id
    finally:
        executor.remove_node(custom)
        custom.destroy_node()
