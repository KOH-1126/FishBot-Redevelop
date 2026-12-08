#pragma once

#include <stdint.h>

namespace ImuConfig {
constexpr int sdaPin = 18;
constexpr int sclPin = 19;
constexpr uint32_t busFrequencyHz = 100000;
constexpr int outputRateHz = 100;
constexpr int64_t outputPeriodUs = 1000000 / outputRateHz;

// FishBot V1.8 LSM6DS3TR-C configuration for both calibration and runtime.
namespace Lsm6ds3trc {
constexpr uint8_t ctrl2Gyro = 0x40; // 104 Hz ODR, ±250 degrees/s.
constexpr uint8_t ctrl3Common = 0x44; // Block data update, address increment, little endian.
constexpr uint8_t ctrl4Common = 0x00; // Bypass LPF1. LPF2 cutoff is 33 Hz at 104 Hz.
constexpr uint8_t ctrl7Gyro = 0x00; // High-performance mode, high-pass filter disabled.
constexpr double degreesPerSecondPerCount = 0.00875;
}
}
