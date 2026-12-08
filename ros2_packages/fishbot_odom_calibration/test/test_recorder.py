import pytest
import rclpy
from rclpy.serialization import deserialize_message
import rosbag2_py
from std_msgs.msg import Int64MultiArray

from fishbot_odom_calibration.recorder import TickRecorder, TICK_TOPIC


@pytest.fixture
def recorder(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '113')
    rclpy.init()
    node = TickRecorder(tmp_path)
    yield node
    node.cancel()
    node.destroy_node()
    rclpy.try_shutdown()


def test_bag_uses_first_and_last_written_frames(recorder):
    recorder._on_sample(Int64MultiArray(data=[123, 20000, 1, 2]))
    recorder.start()
    recorder._on_sample(Int64MultiArray(data=[123, 70000, 3, 4]))
    recorder._on_sample(Int64MultiArray(data=[123, 70000, 100, 200]))
    recorder._on_sample(Int64MultiArray(data=[123, 120000, -7, 16]))
    capture = recorder.stop()
    assert capture.sample_count == 2
    assert (capture.last.left - capture.first.left, capture.last.right - capture.first.right) == (-10, 12)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(capture.bag_path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    messages = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        assert topic == TICK_TOPIC
        messages.append(list(deserialize_message(data, Int64MultiArray).data))
    assert messages == [[123, 70000, 3, 4], [123, 120000, -7, 16]]


def test_rebooted_counter_cannot_be_saved(recorder):
    recorder._on_sample(Int64MultiArray(data=[123, 20000, 1, 2]))
    recorder.start()
    recorder._on_sample(Int64MultiArray(data=[123, 70000, 3, 4]))
    recorder._on_sample(Int64MultiArray(data=[456, 20000, 0, 0]))
    with pytest.raises(RuntimeError, match='主控重启'):
        recorder.stop()
    assert recorder.capture is None
