#pragma once
#include <cstdint>

namespace Config {
constexpr char wifiHostname[] = "fishbot-main-board";
constexpr bool agentAutoDiscovery = true;
constexpr uint16_t agentDiscoveryPort = 8890;
constexpr uint32_t agentDiscoveryPeriodMs = 2000;
constexpr uint32_t agentDiscoveryGraceMs = 1000; // Then try the configured fallback IP.
constexpr uint32_t controlPeriodMs = 20; // 50 Hz, both wheels in one task
constexpr uint32_t commandTimeoutMs = 5000; // 按键指令保持 5 秒；零速度直接停车。
constexpr float maxControlDt = 0.060f; // Disable on a missed control deadline >60 ms.
constexpr int encoderA[2] = {32, 26};
constexpr int encoderB[2] = {33, 25};
constexpr int motorA[2] = {22, 12};
constexpr int motorB[2] = {23, 13};
// Vehicle-forward polarity follows the user-confirmed FishBot wiring notes.
constexpr int encoderSign[2] = {1, 1};
constexpr int motorSign[2] = {1, 1};
constexpr float metersPerTick[2] = {0.0001064374f, 0.0001056711f}; // Left, right.
// The notebook's 65 mm is DIAMETER; r in its equations is the radius.
constexpr double wheelRadiusM = 0.0325;
constexpr double wheelSeparationM = 0.16367; // Calibrated effective wheel track.
constexpr double maxTargetSpeed = 0.45; // Match Twist's float64 at the inclusive limit.
constexpr float initialKp = 400.0f; // Ground PI baseline, paired with the reference ramp.
constexpr float initialKi = 900.0f;
constexpr float initialKd = 0.0f;
constexpr float initialDutyLimit = 95.0f;
constexpr float initialRampRate = 0.3f; // m/s^2; symmetric acceleration/deceleration
constexpr float velocityFilterTau = 0.040f; // s; first-order low pass, 0 disables
constexpr uint32_t odomPublishPeriodMs = 50; // 20 Hz <= encoder/odom update 50 Hz.
constexpr uint32_t timeSyncPeriodMs = 30000;
constexpr uint32_t timeSyncMaxAgeMs = 120000; // 暂时校时失败时沿用旧参考，最多 2 分钟。
// 协方差对角线顺序 x/y/z/roll/pitch/yaw；暂定初值，需实测标定。
constexpr double odomPoseVariance[6] = {0.01, 0.01, 1e6, 1e6, 1e6, 0.04};
constexpr double odomTwistVariance[6] = {0.01, 1e-6, 1e6, 1e6, 1e6, 0.04};
static_assert(odomPublishPeriodMs >= controlPeriodMs, "Odom publication must not exceed sampling rate");
}
