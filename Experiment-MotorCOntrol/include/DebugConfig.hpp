#pragma once

// Debug Wi-Fi is intentionally OFF in the normal fishbot firmware.
// To restore it, build env:fishbot_wifi_debug or set this build macro to 1.
#ifndef EXPERIMENT_ENABLE_DEBUG_WIFI
#define EXPERIMENT_ENABLE_DEBUG_WIFI 0
#endif

#if EXPERIMENT_ENABLE_DEBUG_WIFI
namespace DebugConfig {
constexpr unsigned short commandPort = 1347;
constexpr unsigned short telemetryPort = 1348;
constexpr const char* apSsid = "FishBot-PID";
constexpr const char* apPassword = "fishbotpid";
}
// Saved station credentials are retained locally, but excluded from the normal build.
#if __has_include("WifiSecrets.hpp")
#include "WifiSecrets.hpp"
#endif
#ifndef WIFI_STA_SSID
#define WIFI_STA_SSID ""
#define WIFI_STA_PASSWORD ""
#endif
#endif
