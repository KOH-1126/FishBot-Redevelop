"""Timestamp alignment and the host yaw-rate model."""
from dataclasses import dataclass
import math

import numpy as np

ODOM_MODES = ('encoder', 'fixed20')
PAIR_MAX_AGE_NS = 15_000_000
ODOM_MAX_GAP_S = 0.16
FIRMWARE_IMU_WEIGHT = 0.2


@dataclass(frozen=True)
class Weights:
    alpha_min: float
    alpha_max: float
    omega0_rad_s: float

    def __post_init__(self):
        if not (0 <= self.alpha_min <= self.alpha_max <= 1
                and math.isfinite(self.omega0_rad_s) and self.omega0_rad_s > 0):
            raise ValueError('需要 0 ≤ alpha_min ≤ alpha_max ≤ 1，且 omega0 > 0。')

    def alpha(self, omega_imu):
        speed = abs(omega_imu)
        return self.alpha_min + (self.alpha_max - self.alpha_min) * (
            speed / (speed + self.omega0_rad_s))

    def fuse(self, omega_encoder, omega_imu):
        alpha = self.alpha(omega_imu)
        return (1 - alpha) * omega_encoder + alpha * omega_imu


def stamp_ns(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def encoder_rate(odom_rate, imu_rate, mode):
    if mode == 'encoder':
        return odom_rate
    if mode == 'fixed20':
        weight = FIRMWARE_IMU_WEIGHT
        return (odom_rate - weight * imu_rate) / (1 - weight)
    raise ValueError(f'未知 /odom 来源：{mode}')


def align_rates(odom, imu, mode):
    """Pair each odom stamp with the latest eligible gyro sample, without extrapolation."""
    odom_stamp, odom_rate = map(np.asarray, zip(*sorted(odom.items())))
    imu_stamp, imu_rate = map(np.asarray, zip(*sorted(imu.items())))
    prior = np.searchsorted(imu_stamp, odom_stamp, side='right') - 1
    match = (prior >= 0) & (odom_stamp <= imu_stamp[-1])
    match &= odom_stamp - imu_stamp[np.maximum(prior, 0)] <= PAIR_MAX_AGE_NS
    gyro = imu_rate[prior[match]]
    return odom_stamp[match], encoder_rate(odom_rate[match], gyro, mode), gyro


def verify_stationary_source(odom, imu, mode):
    """Check configured mode on a known stationary window using gyro noise as excitation."""
    if len(odom) < 10 or len(imu) < 30:
        raise ValueError('静止窗口的 /odom 或 /imu 样本不足。')
    stamps, encoder, gyro = align_rates(odom, imu, mode)
    if len(stamps) < 0.8 * len(odom):
        raise ValueError('/odom 与 /imu 的采样时间配对率低于 80%。')
    if np.quantile(np.abs(gyro), 0.9) > 0.028:
        raise ValueError('静止窗口的 IMU 角速度过大，请先让小车停稳。')
    # A stopped encoder is exactly zero, while the fixed blend transmits gyro noise.
    observed = np.array([odom[stamp] for stamp in stamps])
    ratio = np.linalg.norm(observed) / max(np.linalg.norm(gyro), 1e-12)
    matches = ratio < 0.035 if mode == 'encoder' else 0.08 <= ratio <= 0.36
    if not matches or np.quantile(np.abs(encoder), 0.9) > 0.007:
        raise ValueError(f'静止数据与 /odom 来源 {mode} 不一致（角速度 RMS 比 {ratio:.3f}），'
                         '请确认主控烧录模式、车轮停稳且 /odom 由主控发布。')
    return float(ratio)


SAMPLE_RATES = 'sample_rates'
ENCODER_INTERVALS = 'encoder_intervals'
RATE_METHODS = (SAMPLE_RATES, ENCODER_INTERVALS)
MAX_IMU_INTERVAL_GAP_NS = 55_000_000


def odom_yaw(message):
    q = message.pose.pose.orientation
    if (message.child_frame_id != 'base_footprint'
            or not all(map(math.isfinite, (q.z, q.w)))
            or not 0.99 <= math.hypot(q.z, q.w) <= 1.01):
        return None
    return math.atan2(2 * q.z * q.w, q.w * q.w - q.z * q.z)


def interval_rates(odom_stamp, yaw, imu_stamp, gyro):
    """Match encoder angle increments to integrated IMU over the same intervals."""
    left, right = odom_stamp[:-1], odom_stamp[1:]
    if len(imu_stamp) < 2 or not len(left):
        return left[:0], right[:0], yaw[:0], gyro[:0]
    preceding = np.searchsorted(imu_stamp, left, side='right') - 1
    following = np.searchsorted(imu_stamp, right, side='left')
    left_index = np.clip(preceding, 0, len(imu_stamp) - 1)
    right_index = np.clip(following, 0, len(imu_stamp) - 1)
    imu_dt = np.diff(imu_stamp)
    missing = np.r_[0, np.cumsum(imu_dt > MAX_IMU_INTERVAL_GAP_NS)]
    valid = ((preceding >= 0) & (following < len(imu_stamp))
             & (missing[right_index] == missing[left_index])
             & (right - left <= ODOM_MAX_GAP_S * 1e9) & (right > left))
    left, right = left[valid], right[valid]
    imu_angle = np.r_[0.0, np.cumsum(imu_dt * (gyro[:-1] + gyro[1:]) * 0.5e-9)]

    def angle_at(stamps):
        index = np.clip(np.searchsorted(imu_stamp, stamps, side='right') - 1, 0, len(gyro) - 2)
        elapsed_ns = stamps - imu_stamp[index]
        end_rate = gyro[index] + (gyro[index + 1] - gyro[index]) * elapsed_ns / imu_dt[index]
        return imu_angle[index] + (gyro[index] + end_rate) * elapsed_ns * 0.5e-9

    dt = (right - left) * 1e-9
    turn = np.diff(yaw)[valid]
    encoder = np.arctan2(np.sin(turn), np.cos(turn)) / dt
    imu = (angle_at(right) - angle_at(left)) / dt
    return left, right, encoder, imu
