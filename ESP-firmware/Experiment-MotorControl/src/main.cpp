#include <Arduino.h>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include "WheelControl.hpp"
#include "DebugConfig.hpp"

#if EXPERIMENT_ENABLE_DEBUG_WIFI
#include <WiFi.h>
#include <WiFiUdp.h>
#endif

namespace {
String serialCommand;
bool serialOverflow = false;
bool serialStreaming = false;
uint32_t lastSentSequence = UINT32_MAX;
struct Frame {
    float channels[WheelControl::channelCount];
    uint8_t tail[4] = {0, 0, 0x80, 0x7f};
};
static_assert(sizeof(Frame) == 72, "JustFloat frame layout");
struct Request {
    bool serial = true;
#if EXPERIMENT_ENABLE_DEBUG_WIFI
    IPAddress sender;
#endif
};
#if EXPERIMENT_ENABLE_DEBUG_WIFI
WiFiUDP commandUdp, telemetryUdp;
IPAddress telemetryPeer;
uint16_t peerPort = DebugConfig::telemetryPort;
bool subscribed = false;
#endif

bool parseNumber(const char* text, float& value) {
    if (!text || !*text) return false;
    char* end;
    value = strtof(text, &end);
    return *end == '\0' && std::isfinite(value);
}
String statusReply() {
    const auto s = WheelControl::getStatus();
    const float* v = s.telemetry.channels;
    char response[512];
    snprintf(response, sizeof(response),
        "OK enabled=%d fault=%d target=%.3f,%.3f limit=%.1f PID_L=%.3f,%.3f,%.3f PID_R=%.3f,%.3f,%.3f dt_ms=%.3f speed=%.4f,%.4f duty=%.0f,%.0f mode=%s ref=%.4f,%.4f ramp=%.3f",
        s.enabled, s.fault, s.target[0], s.target[1], s.dutyLimit,
        s.gains[0][0], s.gains[0][1], s.gains[0][2], s.gains[1][0], s.gains[1][1], s.gains[1][2],
        v[8], v[2], v[3], v[4], v[5], s.openLoop ? "PWM" : "PID", v[14], v[15], s.rampRate);
    String result(response);
#if EXPERIMENT_ENABLE_DEBUG_WIFI
    result += " wifi=debug STA=" + WiFi.localIP().toString();
    result += strlen(WIFI_STA_SSID) ? " AP=off" : " AP=" + WiFi.softAPIP().toString();
#else
    result += " wifi=off";
#endif
    return result;
}
String odometryReply() {
    WheelControl::Odometry sample;
    const bool ready = WheelControl::getOdometry(sample);
    const auto& s = sample.state;
    char response[512];
    snprintf(response, sizeof(response),
        "OK ODOM ready=%d updated=%d x=%.6f y=%.6f yaw=%.6f vx=%.6f vy=%.6f v=%.6f w=%.6f dt_ms=%.3f time_us=%llu seq=%lu",
        ready, sample.updated, s.pose.x, s.pose.y, s.pose.yaw,
        s.odomVelocity.x, s.odomVelocity.y, s.bodyVelocity.linear, s.bodyVelocity.angular,
        s.dt * 1000, static_cast<unsigned long long>(sample.timestampUs),
        static_cast<unsigned long>(sample.sequence));
    return String(response);
}
String processCommand(char* buffer, const Request& request) {
    char* args[8];
    int count = 0;
    char* save = nullptr;
    for (char* token = strtok_r(buffer, " \t\r\n", &save); token; token = strtok_r(nullptr, " \t\r\n", &save)) {
        if (count == 8) return "ERR too many arguments";
        args[count++] = token;
    }
    if (!count) return "ERR empty command";
    const String cmd(args[0]);
    if (cmd == "STREAM" && count == 2 && request.serial &&
        (!strcmp(args[1], "0") || !strcmp(args[1], "1"))) {
        serialStreaming = !strcmp(args[1], "1");
        return "OK STREAM " + String(serialStreaming ? 1 : 0);
    }
#if EXPERIMENT_ENABLE_DEBUG_WIFI
    if (cmd == "SUB" && count == 2 && !request.serial) {
        float port;
        if (!parseNumber(args[1], port) || port < 1024 || port > 65535 || port != floorf(port)) return "ERR port";
        telemetryPeer = request.sender;
        peerPort = uint16_t(port);
        subscribed = true;
        return "OK SUB " + request.sender.toString() + ":" + String(peerPort);
    }
#endif
    if (cmd == "STATUS" && count == 1) return statusReply();
    if (cmd == "ODOM" && count == 1) return odometryReply();
    if (cmd == "STOP" && count == 1) { WheelControl::stop(); return "OK STOP"; }
    if (cmd == "ENABLE" && count == 1) { WheelControl::enable(); return "OK ENABLE"; }
    if (cmd == "PING" && count == 1) { WheelControl::heartbeat(); return "OK PING"; }
    float a = 0, b = 0, c = 0;
    bool accepted = false;
    if (cmd == "SPEED" && count == 3 && parseNumber(args[1], a) && parseNumber(args[2], b))
        accepted = WheelControl::setTargetSpeeds(a, b);
    else if (cmd == "TWIST" && count == 3 && parseNumber(args[1], a) && parseNumber(args[2], b))
        accepted = WheelControl::setBodyVelocity(a, b);
    else if (cmd == "PWM" && count == 3 && parseNumber(args[1], a) && parseNumber(args[2], b))
        accepted = WheelControl::setOpenLoopDuty(a, b);
    else if (cmd == "RAMP" && count == 2 && parseNumber(args[1], a))
        accepted = WheelControl::setRampRate(a);
    else if (cmd == "LIMIT" && count == 2 && parseNumber(args[1], a))
        accepted = WheelControl::setDutyLimit(a);
    else if (cmd == "PID" && count == 5 && parseNumber(args[2], a) && parseNumber(args[3], b) && parseNumber(args[4], c)) {
        WheelControl::Wheel wheel;
        if (!strcmp(args[1], "L")) wheel = WheelControl::Wheel::Left;
        else if (!strcmp(args[1], "R")) wheel = WheelControl::Wheel::Right;
        else if (!strcmp(args[1], "B")) wheel = WheelControl::Wheel::Both;
        else return "ERR wheel must be L/R/B";
        accepted = WheelControl::setPidGains(wheel, a, b, c);
    }
    return accepted ? "OK " + cmd : "ERR command/range (STOP ENABLE PING SPEED l r TWIST v w ODOM PWM l r STREAM 0/1 PID L/R/B kp ki kd LIMIT percent RAMP m/s^2 STATUS)";
}
#if EXPERIMENT_ENABLE_DEBUG_WIFI
void pollDebugWifi() {
    const int packetSize = commandUdp.parsePacket();
    if (!packetSize) return;
    Request request;
    request.serial = false;
    request.sender = commandUdp.remoteIP();
    const uint16_t port = commandUdp.remotePort();
    char buffer[192];
    String reply;
    if (packetSize >= int(sizeof(buffer))) { commandUdp.clear(); reply = "ERR packet too long"; }
    else {
        const int length = commandUdp.read(reinterpret_cast<uint8_t*>(buffer), sizeof(buffer) - 1);
        if (length > 0) {
            buffer[length] = 0;
            reply = memchr(buffer, 0, length) ? "ERR NUL in command" : processCommand(buffer, request);
        } else reply = "ERR read";
    }
    commandUdp.beginPacket(request.sender, port);
    commandUdp.print(reply);
    commandUdp.endPacket();
}
#endif
} // namespace

void setup() {
    Serial.setTxBufferSize(1024);
    Serial.begin(115200);
    WheelControl::begin();

#if EXPERIMENT_ENABLE_DEBUG_WIFI
    // Use the configured hotspot without advertising an extra robot AP.
    const bool hasStation = strlen(WIFI_STA_SSID) != 0;
    WiFi.mode(hasStation ? WIFI_STA : WIFI_AP);
    if (!hasStation && !WiFi.softAP(DebugConfig::apSsid, DebugConfig::apPassword))
        Serial.println("ERROR WiFi AP start failed");
    WiFi.setSleep(false);
    if (hasStation) WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASSWORD);
    if (!commandUdp.begin(DebugConfig::commandPort)) Serial.println("ERROR command UDP bind failed");
    Serial.println("Wheel control ready; debug Wi-Fi enabled; motors DISABLED.");
#else
    // Wi-Fi startup and credentials are intentionally excluded from this build.
    Serial.println("Wheel control ready; Wi-Fi OFF; motors DISABLED. USB 115200: STATUS / ODOM / SPEED / TWIST / ENABLE / STOP.");
#endif
}

// 功能验收：前进、后退、原地旋转
void testMove(float left, float right) {
    WheelControl::setTargetSpeeds(left, right);
    WheelControl::enable();

    for (int i = 0; i < 250; ++i) {
        WheelControl::heartbeat();
        delay(20);  // 合计约5秒，PID任务仍正常运行
    }

    WheelControl::stop();
    delay(1000);
}

void loop() {
#if EXPERIMENT_ENABLE_DEBUG_WIFI
    pollDebugWifi();
#endif
    for (int n = 0; n < 128 && Serial.available(); ++n) {
        const char ch = Serial.read();
        if (ch == '\n') {
            if (serialOverflow) Serial.println("ERR serial line too long");
            else {
                char buffer[192];
                serialCommand.toCharArray(buffer, sizeof(buffer));
                Serial.println(memchr(buffer, 0, serialCommand.length()) ? "ERR NUL in command" : processCommand(buffer, Request{}));
            }
            serialCommand = "";
            serialOverflow = false;
        } else if (!serialOverflow && serialCommand.length() < 191) serialCommand += ch;
        else serialOverflow = true;
    }
    WheelControl::Telemetry sample;
    if (WheelControl::getTelemetry(sample) && sample.sequence != lastSentSequence) {
        lastSentSequence = sample.sequence;
#if EXPERIMENT_ENABLE_DEBUG_WIFI
        if (subscribed) {
            Frame frame;
            memcpy(frame.channels, sample.channels, sizeof(frame.channels));
            telemetryUdp.beginPacket(telemetryPeer, peerPort);
            telemetryUdp.write(reinterpret_cast<const uint8_t*>(&frame), sizeof(frame));
            telemetryUdp.endPacket();
        }
#endif
        if (serialStreaming) {
            char line[320];
            const float* v = sample.channels;
            const int length = snprintf(line, sizeof(line),
                "d:%.5f,%.5f,%.5f,%.5f,%.0f,%.0f,%.5f,%.5f,%.3f,%.0f,%.0f,%.0f,%.3f,%.1f,%.5f,%.5f,%.3f\n",
                v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15], v[16]);
            if (length > 0 && length < int(sizeof(line)) && Serial.availableForWrite() >= length)
                Serial.write(reinterpret_cast<const uint8_t*>(line), length);
        }
    }
    delay(1);

    // 手动验收时可显式调用testMove；正常loop持续处理串口，不自动运动。
}
