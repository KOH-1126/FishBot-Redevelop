#pragma once
#include <cstddef>
#include <cstdint>

// Shared wheel-speed controller. Velocity units: m/s; positive means forward.
// All setters/readers below are safe to call from tasks, not interrupt handlers.
namespace WheelControl {
constexpr std::size_t channelCount = 17;
enum class Wheel : uint8_t { Left, Right, Both };
struct Telemetry {
    float channels[channelCount] = {};
    uint32_t sequence = 0; // Full precision, unlike the float wire channel.
};
struct Status {
    bool enabled = false;
    bool openLoop = false;
    int fault = 0; // 0 normal; 1 command timeout; 2 timing; 3 encoder read.
    float target[2] = {};
    float gains[2][3] = {};
    float dutyLimit = 0;
    float rampRate = 0;
    bool telemetryReady = false;
    Telemetry telemetry;
};

// Call once from setup(). Initializes PCNT/MCPWM and starts the 50 Hz task.
// Initialization failure aborts via ESP_ERROR_CHECK/configASSERT at zero output.
void begin();
// Sets both external wheel commands atomically; refreshes the 1 s command lease.
// Does not enable motors. Invalid/non-finite/out-of-range pairs are rejected.
bool setTargetSpeeds(float leftMps, float rightMps);
// Idempotent: does not reset a running PI/ramp; clears a latched fault and refreshes lease.
void enable();
// Disables and clears targets; bypasses ramp on next control cycle (<=20 ms nominal).
void stop();
void heartbeat();
Status getStatus();
bool getTelemetry(Telemetry& output); // Latest snapshot, does not consume it.

// Runtime tuning; compiled defaults remain in RobotConfig.hpp.
bool setPidGains(Wheel wheel, float kp, float ki, float kd);
bool setDutyLimit(float percent);
bool setRampRate(float metersPerSecondSquared); // 0 bypass, otherwise <=2.
// Retained for bench diagnostics; normal integrations use setTargetSpeeds().
bool setOpenLoopDuty(float leftPercent, float rightPercent);
}
