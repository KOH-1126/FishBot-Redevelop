import math
import unittest

import numpy as np
from sensor_msgs.msg import LaserScan

from fishbot_imu.yaw_corner import stable_corner, yaw_change
from fishbot_imu.yaw_fit import Trial, fit_adaptive, optimum_fixed
from fishbot_imu.yaw_model import (
    Weights, align_rates, interval_rates, verify_stationary_source,
)


class YawFusionTest(unittest.TestCase):
    def test_fixed20_reconstruction_uses_preceding_sample(self):
        imu = {1_000_000_000: 0.3, 1_010_000_000: 0.5, 1_020_000_000: 0.6}
        odom = {1_005_000_000: 0.8 * 0.4 + 0.2 * 0.3, 1_050_000_000: 0.65}
        stamps, encoder, gyro = align_rates(odom, imu, 'fixed20')
        np.testing.assert_array_equal(stamps, [1_005_000_000])
        np.testing.assert_allclose(encoder, [0.4])
        np.testing.assert_allclose(gyro, [0.3])
        np.testing.assert_allclose(align_rates(odom, imu, 'encoder')[1],
                                   [odom[1_005_000_000]])

    def test_stationary_check_distinguishes_odom_sources(self):
        imu = {i * 10_000_000: 0.005 * math.sin(i) for i in range(100)}
        fixed = {t + 2_000_000: 0.2 * imu[t] for t in list(imu)[::5]}
        encoder = dict.fromkeys(fixed, 0.0)
        self.assertAlmostEqual(verify_stationary_source(fixed, imu, 'fixed20'), 0.2)
        self.assertEqual(verify_stationary_source(encoder, imu, 'encoder'), 0.0)
        with self.assertRaises(ValueError):
            verify_stationary_source(encoder, imu, 'fixed20')

    def test_interval_rates_unwrap_encoder_and_integrate_gyro_at_exact_edges(self):
        odom_stamp = np.array([5, 35, 55]) * 1_000_000
        true_yaw = math.pi - 0.01 + odom_stamp * 1e-9 * 0.6
        measured_yaw = (true_yaw + math.pi) % math.tau - math.pi
        imu_stamp = np.arange(0, 61, 10) * 1_000_000
        gyro = 0.2 + imu_stamp * 2e-8
        left, right, encoder, imu = interval_rates(odom_stamp, measured_yaw, imu_stamp, gyro)
        np.testing.assert_array_equal(left, odom_stamp[:-1])
        np.testing.assert_array_equal(right, odom_stamp[1:])
        np.testing.assert_allclose(encoder, [0.6, 0.6])
        np.testing.assert_allclose(imu, [0.6, 1.1])
        left, _, _, _ = interval_rates(odom_stamp, measured_yaw, imu_stamp[[0, -1]], gyro[[0, -1]])
        self.assertEqual(len(left), 0)

    @staticmethod
    def scan_at(yaw, occluders=()):
        scan = LaserScan()
        scan.header.frame_id = 'laser_link'
        scan.angle_increment = math.tau / 720
        scan.range_min, scan.range_max = 0.1, 6.0
        angles = yaw - np.arange(720) * scan.angle_increment
        cosine, sine = np.cos(angles), np.sin(angles)
        with np.errstate(divide='ignore'):
            x, y = 0.48 / cosine, 0.68 / sine
        distances = np.minimum(np.where(x > 0, x, np.inf),
                               np.where(y > 0, y, np.inf))
        for x, y, radius in occluders:
            distance = x * cosine + y * sine
            square = distance**2 + radius**2 - x**2 - y**2
            hit = (square >= 0) & (distance > 0)
            distances[hit] = np.minimum(distances[hit], distance[hit] - np.sqrt(square[hit]))
        scan.ranges = distances.tolist()
        return scan

    def test_downward_laser_axes_preserve_body_yaw_sign(self):
        before, _ = stable_corner([self.scan_at(0)] * 4)
        for degrees in (-60, 65):
            after, _ = stable_corner([self.scan_at(math.radians(degrees))] * 4)
            angle, shift = yaw_change(before, after)
            self.assertAlmostEqual(math.degrees(angle), degrees, places=2)
            self.assertLess(shift, 0.001)

    def test_moving_feet_and_fixed_pillar_do_not_rotate_wall_reference(self):
        before, _ = stable_corner([
            self.scan_at(0, ((0.28, 0.45, 0.09), (0.34, y, 0.07)))
            for y in np.linspace(-0.55, 0.65, 11)
        ])
        after, quality = stable_corner([
            self.scan_at(math.radians(52), ((0.28, 0.45, 0.09), (x, 0.5, 0.09)))
            for x in np.linspace(-0.60, 0.34, 11)
        ])
        angle, shift = yaw_change(before, after)
        self.assertAlmostEqual(math.degrees(angle), 52, places=1)
        self.assertLess(shift, 0.01)
        self.assertGreater(min(quality['persistent_wall_cells']), 15)

    def test_fit_recovers_known_increasing_weight(self):
        reference = Weights(0.05, 0.85, 0.4)
        trials = []
        for i, speed in enumerate((0.18, 0.35, 0.65, 0.9, 1.2, 1.5)):
            times = np.linspace(0, 1, 41)
            gyro = np.full_like(times, speed)
            encoder = np.full_like(times, speed * 0.85)
            truth = reference.fuse(encoder, gyro)[0]
            trials.append(Trial(str(i), 'train', speed, truth, times, encoder, gyro,
                                np.zeros(times.size, dtype=bool), {}))
        found, _ = fit_adaptive(trials, optimum_fixed(trials))
        for key, value in vars(reference).items():
            self.assertAlmostEqual(getattr(found, key), value, places=3)


if __name__ == '__main__':
    unittest.main()
