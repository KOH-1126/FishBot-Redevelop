#pragma once

namespace ImuCalibration {
// FishBot chip axes. Source: data/imu/static_bias/analysis/gyro_static_bias_summary.txt.
constexpr double gyroBiasRadS[] = {0.024536, -0.049466, -0.012247};
constexpr double gyroScale[] = {1.0, 1.0, 1.0};
} // namespace ImuCalibration
