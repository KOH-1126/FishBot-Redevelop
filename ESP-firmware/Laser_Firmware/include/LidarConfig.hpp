#pragma once
#include <stdint.h>

namespace config {
constexpr uint32_t kBaud = 115200;
constexpr uint32_t kSerialBuffer = 4096;
constexpr uint32_t kSerialTimeoutMs = 5000;
constexpr uint32_t kStartupRetryMs = 15000;
constexpr uint16_t kBins = 720;       // 0.5 degrees; empty bins remain empty.
constexpr bool kSparse = true;       // Validity bitmap + measured distances.
constexpr uint16_t kPort = 8889;
constexpr uint16_t kRangeMinMm = 100;
constexpr uint16_t kRangeMaxMm = 6000;
constexpr uint8_t kStatusLedPin = 2;
constexpr bool kStatusLedActiveLow = true;
constexpr uint32_t kStatusLedPulseMs = 20;
// DHCP on the board; host subscriptions override this fallback destination.
constexpr char kFallbackHost[] = "10.58.106.75";
// Mounting adjustment in ROS counterclockwise degrees.
constexpr float kMountYawDeg = 0.0f;
}  // namespace config
