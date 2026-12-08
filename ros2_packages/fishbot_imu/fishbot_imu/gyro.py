import math

import serial


# FishBot's chip-axis values from data/imu/static_bias/analysis/gyro_static_bias_summary.txt.
GYRO_BIAS_RAD_S = (0.024536, -0.049466, -0.012247)
AXES = ('x', 'y', 'z')
CSV_HEADER = (
    'timestamp_s', 'gyro_x_rad_s', 'gyro_y_rad_s', 'gyro_z_rad_s',
    'gyro_x_raw', 'gyro_y_raw', 'gyro_z_raw',
)
MAX_LINE_BYTES = 128
STREAM_TIMEOUT_S = 3.0


def subtract_bias(rates):
    return tuple(rate - bias for rate, bias in zip(rates, GYRO_BIAS_RAD_S))


def parse_sample(line):
    """Read one CSV row from the firmware and retain the original field text."""
    if len(line) > MAX_LINE_BYTES:
        return None
    try:
        stamp, gx, gy, gz, wx, wy, wz = line.decode('ascii').strip().split(',')
        timestamp = float(stamp)
        counts = tuple(map(int, (gx, gy, gz)))
        rates = tuple(map(float, (wx, wy, wz)))
    except ValueError:
        return None
    if (not math.isfinite(timestamp) or timestamp < 0
            or any(not -32768 <= count <= 32767 for count in counts)
            or not all(map(math.isfinite, rates))):
        return None
    return timestamp, rates, (stamp, wx, wy, wz, gx, gy, gz)


class GyroStream:
    """Nonblocking USB reader for the ESP32 imu_raw firmware."""

    def __init__(self, device):
        self.port = serial.Serial(baudrate=115200, timeout=0, exclusive=True)
        self.port.dtr = False
        self.port.rts = False
        self.port.port = str(device)
        self.port.open()
        self.buffer = b''

    def read(self):
        lines = (self.buffer + self.port.read(4096)).split(b'\n')
        self.buffer = lines.pop()[:MAX_LINE_BYTES + 1]
        for line in lines:
            if line.startswith(b'# I2C sample read failed'):
                raise ValueError(line.decode('ascii'))
            sample = parse_sample(line)
            if sample is not None:
                yield sample

    def close(self):
        self.port.close()
