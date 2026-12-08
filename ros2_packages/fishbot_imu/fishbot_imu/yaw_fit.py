"""Fit the adaptive yaw model against independent LiDAR turn angles."""
import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from scipy.optimize import minimize_scalar
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64MultiArray

from .yaw_corner import stable_corner, yaw_change
from .yaw_model import (
    ENCODER_INTERVALS, ODOM_MAX_GAP_S, RATE_METHODS, SAMPLE_RATES, Weights,
    align_rates, interval_rates, odom_yaw, stamp_ns,
)

TOPICS = {
    '/odom': Odometry, '/imu': Imu, '/scan': LaserScan, '/cmd_vel': Twist,
}
LEGACY_TOPIC = '/fishbot/yaw_fusion'


@dataclass
class Trial:
    name: str
    phase: str
    command: float
    reference: float
    times: np.ndarray
    encoder: np.ndarray
    gyro: np.ndarray
    still: np.ndarray
    quality: dict

    def integral(self, rates):
        return float(np.trapz(rates, self.times))


def read_bag(path, legacy):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {LEGACY_TOPIC: Float64MultiArray, '/cmd_vel': Twist} if legacy else TOPICS
    rows = {topic: [] for topic in types}
    while reader.has_next():
        topic, raw, record_ns = reader.read_next()
        if topic in types:
            rows[topic].append((record_ns, deserialize_message(raw, types[topic])))
    return rows


def motion_interval(commands):
    moving = [(t, msg) for t, msg in commands if abs(msg.angular.z) > 0.01]
    if not moving:
        raise ValueError('没有旋转指令。')
    start = moving[0][0]
    last = moving[-1][0]
    stop = next((t for t, msg in commands if t > last and msg.angular.z == 0), None)
    angle_rates = [msg.angular.z for _, msg in moving]
    rate = float(np.median(angle_rates))
    if (stop is None or max(abs(x - rate) for x in angle_rates) > 0.03
            or any(msg.linear.x != 0 for _, msg in commands)):
        raise ValueError('需要一段恒定原地旋转指令和明确的停车指令。')
    return start, stop, rate


def reference_from_scans(scans, start, stop):
    scan_rows = [(stamp_ns(msg), msg) for _, msg in scans if msg.scan_time > 0]
    before = [(t, msg) for t, msg in scan_rows
              if t >= start - 1_450_000_000
              and t + msg.scan_time * 1e9 <= start - 150_000_000]
    after = [(t, msg) for t, msg in scan_rows
             if stop + 600_000_000 <= t <= stop + 1_800_000_000]
    corner0, quality0 = stable_corner([msg for _, msg in before])
    corner1, quality1 = stable_corner([msg for _, msg in after])
    angle, translation = yaw_change(corner0, corner1)
    first = int(np.median([t for t, _ in before]))
    last = int(np.median([t for t, _ in after]))
    quality = {'before': quality0, 'after': quality1, 'translation_m': translation}
    return angle, first, last, quality


def sensor_series(rows):
    odom = {stamp_ns(msg): msg.twist.twist.angular.z for _, msg in rows['/odom']
            if msg.child_frame_id == 'base_footprint'
            and math.isfinite(msg.twist.twist.angular.z)}
    imu = {stamp_ns(msg): msg.angular_velocity.z for _, msg in rows['/imu']
           if msg.header.frame_id == 'imu_link' and math.isfinite(msg.angular_velocity.z)}
    if not odom or not imu:
        raise ValueError('缺少有效的 /odom 或 /imu。')
    return odom, imu


def legacy_series(rows, path, start, stop):
    summary = json.loads((path / 'summary.json').read_text())
    if not summary['lidar_quality_pass'] or not summary['stationary_after']:
        raise ValueError('旧记录未通过原雷达质量检查。')
    # The legacy /odom topic already contains host fusion. Use the logged
    # encoder and IMU inputs and the saved stationary scan match instead.
    samples = {
        int(msg.data[0]) * 1_000_000_000 + int(msg.data[1]): (msg.data[5], msg.data[6])
        for _, msg in rows[LEGACY_TOPIC] if len(msg.data) == 10
        and msg.data[9] == 1.0 and all(map(math.isfinite, msg.data))
    }
    if not samples:
        raise ValueError('旧记录缺少有效的成对诊断数据。')
    stamps, encoder, gyro = map(np.asarray, zip(*(
        (stamp, *rates) for stamp, rates in sorted(samples.items()))))
    angle = math.radians(summary['lidar']['angle_deg'])
    quality = {'reference': 'legacy_scan_match',
               'bearing_spread_deg': summary['lidar_repeat_spread_deg'],
               'translation_m': summary['lidar']['translation_m']}
    return (stamps, encoder, gyro, angle, start - 480_000_000,
            stop + 1_100_000_000, quality)


def matched_interval_series(rows, imu, first, last):
    odom = {stamp_ns(msg): yaw for _, msg in rows['/odom']
            if (yaw := odom_yaw(msg)) is not None}
    if len(odom) < 2 or len(imu) < 2:
        raise ValueError('缺少有效的编码器姿态或 IMU 数据。')
    odom_stamp, yaw = map(np.asarray, zip(*sorted(odom.items())))
    imu_stamp, gyro = map(np.asarray, zip(*sorted(imu.items())))
    left, right, encoder, gyro = interval_rates(odom_stamp, yaw, imu_stamp, gyro)
    inside = (left < last) & (right > first)
    l = np.maximum(left[inside], first)
    r = np.minimum(right[inside], last)
    if len(l) == 0 or l[0] != first or r[-1] != last or np.any(l[1:] != r[:-1]):
        raise ValueError('编码器与 IMU 同窗平均未连续覆盖雷达参考区间。')
    # Repeat the shared boundary times to integrate the piecewise constant rates exactly.
    grid = (np.column_stack((l, r)).ravel() - first) * 1e-9
    return grid, np.repeat(encoder[inside], 2), np.repeat(gyro[inside], 2)


def load_trial(path, legacy, rate_method=None):
    if legacy:
        rate_method = SAMPLE_RATES
        phase = 'train' if path.name.startswith('train_') else 'verify'
    else:
        manifest = json.loads((path / 'trial.json').read_text())
        if manifest['status'] != 'complete':
            raise ValueError('试次未完成。')
        phase = manifest['phase']
        if rate_method is None:
            rate_method = ENCODER_INTERVALS if manifest['odom_mode'] == 'encoder' else SAMPLE_RATES
        if rate_method == ENCODER_INTERVALS and manifest['odom_mode'] != 'encoder':
            raise ValueError('姿态增量平均需要模式 0 的纯编码器 /odom。')
    rows = read_bag(path if legacy else path / 'bag', legacy)
    start, stop, command = motion_interval(rows['/cmd_vel'])
    if legacy:
        stamps, encoder, gyro, angle, first, last, quality = legacy_series(
            rows, path, start, stop)
    else:
        angle, first, last, quality = reference_from_scans(rows['/scan'], start, stop)
        odom, imu = sensor_series(rows)
        quality['odom_mode'] = manifest['odom_mode']
        if rate_method == ENCODER_INTERVALS:
            grid, encoder, gyro = matched_interval_series(rows, imu, first, last)
        else:
            stamps, encoder, gyro = align_rates(odom, imu, manifest['odom_mode'])
            source_count = sum(first <= t <= last for t in odom)
            if source_count == 0 or np.count_nonzero((stamps >= first) & (stamps <= last)) < 0.8 * source_count:
                raise ValueError('积分窗口内 /odom 与 /imu 的配对率低于 80%。')
    quality['rate_method'] = rate_method
    angle_limit_deg = 90 if legacy else 85
    if not math.radians(8) <= angle * np.sign(command) <= math.radians(angle_limit_deg):
        raise ValueError(f'雷达参考转角与指令方向或范围不符（{math.degrees(angle):.2f}°）。')
    if quality['translation_m'] > 0.18:
        raise ValueError('两次扫描的墙角平移超过 0.18 m。')
    if rate_method == SAMPLE_RATES:
        inside = (stamps > first) & (stamps < last)
        if len(stamps) < 2 or stamps[0] > first or stamps[-1] < last:
            raise ValueError('传感器未覆盖完整雷达参考区间。')
        edges = np.flatnonzero((stamps[1:] > first) & (stamps[:-1] < last))
        if len(edges) == 0 or np.max(stamps[edges + 1] - stamps[edges]) * 1e-9 > ODOM_MAX_GAP_S:
            raise ValueError('积分窗口内配对样本的间隔超过 160 ms。')
        times = (stamps - first) * 1e-9
        duration = (last - first) * 1e-9
        grid = np.r_[0, times[inside], duration]
        encoder = np.interp(grid, times, encoder)
        gyro = np.interp(grid, times, gyro)
    still = (grid < (start - first) * 1e-9 - 0.15) | (grid > (stop - first) * 1e-9 + 0.6)
    if np.count_nonzero(still) < 5 or np.quantile(np.abs(gyro[still]), 0.9) > 0.035:
        raise ValueError('转前或转后静止窗口不成立。')
    return Trial(path.name, phase, command, angle, grid, encoder, gyro, still, quality)


def optimum_fixed(trials):
    errors = np.array([trial.reference - trial.integral(trial.encoder) for trial in trials])
    delta = np.array([trial.integral(trial.gyro - trial.encoder) for trial in trials])
    strength = delta @ delta
    return float(np.clip((delta @ errors) / strength, 0, 1)) if strength > 1e-12 else 0.0


def fit_adaptive(trials, fixed_alpha):
    target = np.array([trial.reference - trial.integral(trial.encoder) for trial in trials])
    full = np.array([trial.integral(trial.gyro - trial.encoder) for trial in trials])

    def solve(omega0):
        weighted = np.array([
            trial.integral((trial.gyro - trial.encoder) * Weights(0, 1, omega0).alpha(trial.gyro))
            for trial in trials
        ])
        design = np.column_stack((full - weighted, weighted))
        # The feasible triangle is 0 ≤ alpha_min ≤ alpha_max ≤ 1.
        # If its unconstrained optimum is outside, one of the three edges is optimal.
        low, high = np.linalg.lstsq(design, target, rcond=None)[0]
        choices = [(fixed_alpha, fixed_alpha)]
        if 0 <= low <= high <= 1:
            choices.append((low, high))
        for column, offset, other in ((1, 0, 0), (0, weighted, 1)):
            edge = design[:, column]
            norm = edge @ edge
            value = float(np.clip(edge @ (target - offset) / norm, 0, 1)) if norm > 1e-12 else 0.0
            choices.append((other, value) if column == 1 else (value, other))
        best = min(choices, key=lambda params: np.linalg.norm(design @ params - target))
        return float(np.linalg.norm(design @ best - target) / np.sqrt(len(trials))), Weights(
            *map(float, best), float(omega0))

    search = np.geomspace(0.05, 3.0, 49)
    scores = np.array([solve(omega0)[0] for omega0 in search])
    best_index = int(np.argmin(scores))
    if np.ptp(scores) < math.radians(0.001):
        return solve(0.4)[1], True
    lower, upper = search[max(0, best_index - 1)], search[min(len(search) - 1, best_index + 1)]
    refined = minimize_scalar(lambda omega0: solve(omega0)[0], bounds=(lower, upper), method='bounded')
    score, tuned = min((solve(search[best_index]), solve(refined.x)), key=lambda item: item[0])
    fixed = np.linalg.norm(full * fixed_alpha - target) / np.sqrt(len(trials))
    weak = (abs(tuned.alpha_max - tuned.alpha_min) < 0.02
            or best_index in (0, len(search) - 1) or fixed - score < math.radians(0.02))
    return tuned, bool(weak)


def evaluate(trials, weights):
    errors, stationary = [], []
    for trial in trials:
        rates = weights.fuse(trial.encoder, trial.gyro)
        error = math.degrees(trial.integral(rates) - trial.reference)
        errors.append(error)
        stationary.append(rates[trial.still])
    return {
        'angle_rmse_deg': float(np.sqrt(np.mean(np.square(errors)))),
        'angle_mae_deg': float(np.mean(np.abs(errors))),
        'max_abs_angle_error_deg': float(np.max(np.abs(errors))),
        'stationary_rate_rms_rad_s': float(np.sqrt(np.mean(np.square(np.concatenate(stationary))))),
        'angle_errors_deg': dict(zip((trial.name for trial in trials), errors)),
    }


def main():
    parser = argparse.ArgumentParser(description='用墙角雷达参考拟合并验证航向角速度权重。')
    parser.add_argument('session', type=Path)
    parser.add_argument('--legacy', action='store_true', help='重放旧诊断与已保存的雷达参考')
    parser.add_argument('--report', type=Path)
    parser.add_argument('--rate-method', choices=RATE_METHODS)
    args = parser.parse_args()
    try:
        trials, rejected = [], {}
        for path in sorted(args.session.iterdir()):
            if not path.is_dir():
                continue
            required = 'metadata.yaml' if args.legacy else 'trial.json'
            if not (path / required).is_file():
                continue
            if args.legacy and not path.name.startswith(('train_', 'verify_')):
                continue
            try:
                trials.append(load_trial(path, args.legacy, args.rate_method))
            except (ValueError, RuntimeError, OSError, KeyError) as error:
                rejected[path.name] = str(error)
        train = [trial for trial in trials if trial.phase == 'train']
        verify = [trial for trial in trials if trial.phase == 'verify']
        train_cells = {(round(abs(trial.command), 2), int(np.sign(trial.command))) for trial in train}
        verify_cells = {(round(abs(trial.command), 2), int(np.sign(trial.command))) for trial in verify}
        paired_speeds = {speed for speed, direction in train_cells
                         if direction == 1 and (speed, -1) in train_cells}
        if len(paired_speeds) < 3 or not verify:
            raise ValueError(f'至少需要三个双向训练速度档及留出试次。'
                             f'已接受训练 {len(train)} 次、留出 {len(verify)} 次，拒收 {rejected}')
        if not args.legacy and len({trial.quality['odom_mode'] for trial in trials}) != 1:
            raise ValueError('同一拟合需要使用同一种 /odom 输入来源。')
        fixed = optimum_fixed(train)
        tuned, weak = fit_adaptive(train, fixed)
        models = {'encoder': Weights(0, 0, 1), 'imu': Weights(1, 1, 1),
                  'firmware_fixed20': Weights(0.2, 0.2, 1),
                  'trained_fixed': Weights(fixed, fixed, 1), 'adaptive': tuned}
        report = {
            'source': 'legacy_diagnostic' if args.legacy else trials[0].quality['odom_mode'],
            'speed_input': 'abs(omega_imu)',
            'rate_method': trials[0].quality['rate_method'],
            'trained_on': 'stationary LiDAR endpoint angle RMSE',
            'adaptive_parameters': asdict(tuned),
            'alpha_at_rad_s': {str(speed): tuned.alpha(speed) for speed in (0, 0.35, 0.5, 0.8, 1.2)},
            'fixed_alpha': fixed,
            'omega0_weakly_constrained': weak,
            'train_speed_direction_cells': sorted(train_cells),
            'verify_speed_direction_cells': sorted(verify_cells),
            'verify_covers_training_directions_and_speeds': train_cells <= verify_cells,
            'scores': {name: {'train': evaluate(train, model), 'verify': evaluate(verify, model)}
                       for name, model in models.items()},
            'trials': {trial.name: {
                'phase': trial.phase,
                'command_rad_s': trial.command,
                'reference_yaw_deg': math.degrees(trial.reference),
                'imu_abs_rate_p95_rad_s': float(np.quantile(np.abs(trial.gyro), 0.95)),
                'reference_quality': trial.quality,
            } for trial in trials},
            'rejected': rejected,
        }
        result = json.dumps(report, ensure_ascii=False, indent=2)
        if args.report:
            with args.report.open('x') as stream:
                stream.write(result + '\n')
        print(result)
    except (ValueError, OSError) as error:
        parser.exit(1, f'{error}\n')
