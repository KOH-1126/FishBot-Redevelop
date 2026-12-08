from dataclasses import dataclass
from pathlib import Path
from time import monotonic_ns
from uuid import uuid4

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
import rosbag2_py
from std_msgs.msg import Int64MultiArray

from .records import timestamp


TICK_TOPIC = '/wheel_ticks'
MAX_GAP_NS = 1_000_000_000


@dataclass(frozen=True)
class TickSample:
    boot_id: int
    sample_us: int
    left: int
    right: int


@dataclass
class Capture:
    trial_id: str
    created_at: str
    bag_path: Path
    writer: rosbag2_py.SequentialWriter
    last_received_ns: int
    first: TickSample | None = None
    last: TickSample | None = None
    sample_count: int = 0
    error: str = ''


class TickRecorder(Node):
    def __init__(self, directory):
        super().__init__('fishbot_odom_calibration')
        self.bag_directory = Path(directory) / 'bags'
        self.bag_directory.mkdir(parents=True, exist_ok=True)
        self.capture = None
        self.latest_received_ns = None
        self.create_subscription(Int64MultiArray, TICK_TOPIC, self._on_sample, qos_profile_sensor_data)

    def connection_status(self):
        if self.count_publishers(TICK_TOPIC) > 1:
            return False, '检测到多个编码器发布者，请只保留一辆车。'
        if (self.latest_received_ns is None
                or monotonic_ns() - self.latest_received_ns >= MAX_GAP_NS):
            return False, f'等待 {TICK_TOPIC} 编码器数据'
        return True, '编码器已连接'

    def start(self):
        if self.capture is not None:
            raise RuntimeError('已有测量正在录制。')
        connected, status = self.connection_status()
        if not connected:
            raise RuntimeError(status)
        trial_id = uuid4().hex
        bag_path = self.bag_directory / trial_id
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(bag_path), storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        try:
            writer.create_topic(rosbag2_py.TopicMetadata(
                name=TICK_TOPIC, type='std_msgs/msg/Int64MultiArray', serialization_format='cdr'))
        except Exception:
            writer.close()
            raise
        self.capture = Capture(trial_id, timestamp(), bag_path, writer, monotonic_ns())

    def _on_sample(self, message):
        if len(message.data) != 4 or message.data[1] <= 0:
            return
        sample = TickSample(*message.data)
        now = monotonic_ns()
        self.latest_received_ns = now
        capture = self.capture
        if capture is None or capture.error:
            return
        if now - capture.last_received_ns >= MAX_GAP_NS:
            capture.error = '编码器数据中断，请重新测量。'
        elif capture.last and capture.last.boot_id != sample.boot_id:
            capture.error = '测量期间主控重启或更换，请重新测量。'
        elif capture.last and sample.sample_us <= capture.last.sample_us:
            return
        elif capture.last and (sample.sample_us - capture.last.sample_us) * 1000 >= MAX_GAP_NS:
            capture.error = '主控采样中断，请重新测量。'
        if capture.error:
            return
        try:
            capture.writer.write(TICK_TOPIC, serialize_message(message), self.get_clock().now().nanoseconds)
        except (RuntimeError, OSError) as error:
            capture.error = f'rosbag 写入失败：{error}'
            return
        if capture.first is None:
            capture.first = sample
        capture.last = sample
        capture.last_received_ns = now
        capture.sample_count += 1

    def recording_error(self):
        capture = self.capture
        if capture.error:
            return capture.error
        if monotonic_ns() - capture.last_received_ns >= MAX_GAP_NS:
            return '编码器数据中断，请重新测量。'
        if self.count_publishers(TICK_TOPIC) > 1:
            return '测量期间检测到多个编码器发布者，请重新测量。'
        return ''

    def _close(self):
        capture, self.capture = self.capture, None
        if capture is not None:
            capture.writer.close()
        return capture

    def stop(self):
        if self.capture is None:
            raise RuntimeError('当前没有正在进行的测量。')
        error = self.recording_error()
        capture = self._close()
        if error:
            raise RuntimeError(error)
        if capture.sample_count < 2:
            raise RuntimeError('样本不足。请开始录制后再移动小车。')
        return capture

    def cancel(self):
        self._close()
