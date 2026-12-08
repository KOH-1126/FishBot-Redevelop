import csv
from datetime import datetime
import math

from .gyro import AXES, CSV_HEADER, GYRO_BIAS_RAD_S, subtract_bias


SAMPLE_HEADER = (*CSV_HEADER, *(f'gyro_{axis}_raw_rad_s' for axis in AXES))
TRIAL_HEADER = (
    'created_at', 'samples_file', 'angle_deg', 'angle_rad', 'imu_angle_rad',
    'start_timestamp_s', 'end_timestamp_s', 'duration_s', 'sample_count', 'max_gap_s',
    'peak_abs_raw_z_deg_s', 'z_sign', *(f'bias_{axis}_rad_s' for axis in AXES),
)


class RotationCapture:
    def __init__(self, directory, z_sign):
        self.created_at = datetime.now().astimezone()
        self.path = directory / self.created_at.strftime('rotation_%Y%m%d_%H%M%S_%f.csv')
        self.partial_path = self.path.with_suffix('.csv.part')
        self.z_sign = z_sign
        self.sample_count = 0
        self.start_time = self.end_time = 0.0
        self.last_z = self.integral = self.max_gap = self.peak_raw_z = 0.0
        self.file = self.partial_path.open('x', newline='', encoding='ascii')
        self.writer = csv.writer(self.file)
        try:
            self.writer.writerow(SAMPLE_HEADER)
        except OSError:
            self.close()
            raise

    def append(self, stamp, rates, row):
        corrected = subtract_bias(rates)
        z = self.z_sign * corrected[2]
        if self.sample_count:
            dt = stamp - self.end_time
            if dt <= 0:
                raise ValueError('ESP32 时间戳未递增，请检查主控是否重启。')
            self.integral += (self.last_z + z) * dt / 2
            self.max_gap = max(self.max_gap, dt)
        else:
            self.start_time = stamp
        self.writer.writerow((row[0], *(f'{value:.8f}' for value in corrected), *row[4:], *row[1:4]))
        self.sample_count += 1
        self.end_time = stamp
        self.last_z = z
        self.peak_raw_z = max(self.peak_raw_z, abs(rates[2]))

    @property
    def duration(self):
        return self.end_time - self.start_time

    def close(self):
        self.file.close()

    def finish(self):
        self.close()
        if self.sample_count < 2:
            raise ValueError('有效样本少于两帧，请重新测量。')
        self.partial_path.rename(self.path)

    def trial_row(self, angle_text):
        try:
            angle_deg = float(angle_text)
        except ValueError:
            angle_deg = math.nan
        if not math.isfinite(angle_deg) or angle_deg == 0:
            raise ValueError('请输入非零的有符号累计角度，例如 360 或 -1080。')
        return dict(zip(TRIAL_HEADER, (
            self.created_at.isoformat(timespec='seconds'), self.path.name,
            str(angle_deg), str(math.radians(angle_deg)), str(self.integral),
            f'{self.start_time:.6f}', f'{self.end_time:.6f}', f'{self.duration:.6f}',
            str(self.sample_count), f'{self.max_gap:.6f}', str(math.degrees(self.peak_raw_z)),
            str(self.z_sign), *map(str, GYRO_BIAS_RAD_S),
        )))


def read_trials(path):
    if not path.exists():
        return []
    with path.open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(TRIAL_HEADER):
            raise ValueError(f'无法识别测量汇总的列名：{path}')
        return list(reader)


def write_trials(path, rows):
    temporary = path.with_suffix('.csv.tmp')
    try:
        with temporary.open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, TRIAL_HEADER)
            writer.writeheader()
            writer.writerows(rows)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)
