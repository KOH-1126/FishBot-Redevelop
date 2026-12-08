import math

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


TOPIC = '/imu/gyro_samples'
BATCH_ROWS = 10
ROW_WIDTH = 7


def decode_batch(values):
    """Decode an ESP32 batch into the same sample tuples as the Step 5 reader."""
    if len(values) != BATCH_ROWS * ROW_WIDTH or not all(map(math.isfinite, values)):
        raise ValueError('收到无效的 IMU 数据包，请确认主控使用当前 Wi-Fi 固件。')
    samples = []
    for offset in range(0, len(values), ROW_WIDTH):
        timestamp, x, y, z, *rates = values[offset:offset + ROW_WIDTH]
        counts = (x, y, z)
        if timestamp < 0 or any(not -32768 <= count <= 32767 or count != int(count) for count in counts):
            raise ValueError('收到无效的 IMU 时间戳或原始计数。')
        row = (f'{timestamp:.6f}', *(f'{rate:.8f}' for rate in rates), *(str(int(count)) for count in counts))
        samples.append((timestamp, rates, row))
    return samples


class WifiGyroStream:
    def __init__(self, topic):
        self.node = Node('measure_imu_rotation')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.batches = []
        try:
            self.subscription = self.node.create_subscription(
                Float64MultiArray, topic, self.batches.append, 32)
        except Exception:
            self.close()
            raise

    def read(self):
        for _ in range(8):
            self.executor.spin_once(timeout_sec=0)
        batches = self.batches.copy()
        self.batches.clear()
        for batch in batches:
            yield from decode_batch(batch.data)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
