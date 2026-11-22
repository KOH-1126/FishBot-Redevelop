#pragma once
#include <cstdint>

namespace Config {
constexpr uint32_t controlPeriodMs = 20; // 50 Hz, both wheels in one task
constexpr uint32_t commandTimeoutMs = 1000;
constexpr float maxControlDt = 0.060f; // Disable on a missed control deadline >60 ms.
constexpr int encoderA[2] = {32, 26};
constexpr int encoderB[2] = {33, 25};
constexpr int motorA[2] = {22, 12};
constexpr int motorB[2] = {23, 13};
// Vehicle-forward polarity follows the user-confirmed FishBot wiring notes.
constexpr int encoderSign[2] = {1, 1};
constexpr int motorSign[2] = {1, 1};
constexpr float metersPerTick[2] = {0.000103323562367f, 0.000103323562367f};
// The notebook's 65 mm is DIAMETER; r in its equations is the radius.
constexpr double wheelRadiusM = 0.0325;
constexpr double wheelSeparationM = 0.174; // 2*l, l = 87 mm
constexpr float maxTargetSpeed = 0.45f;
constexpr float initialKp = 400.0f; // Ground PI baseline, paired with the reference ramp.
constexpr float initialKi = 900.0f;
constexpr float initialKd = 0.0f;
constexpr float initialDutyLimit = 95.0f;
constexpr float initialRampRate = 0.3f; // m/s^2; symmetric acceleration/deceleration
constexpr float velocityFilterTau = 0.040f; // s; first-order low pass, 0 disables
}
