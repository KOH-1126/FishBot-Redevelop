#include "WheelControl.hpp"
#include "PidController.hpp"
#include "SpeedRamp.hpp"
#include "RobotConfig.hpp"
#include <Arduino.h>
#include <Esp32McpwmMotor.h>
#include <driver/pulse_cnt.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cmath>
#include <cstring>

namespace WheelControl {
namespace {
Esp32McpwmMotor motor;
pcnt_unit_handle_t encoders[2] = {};
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
struct Settings {
    float target[2] = {};
    float gains[2][3] = {{Config::initialKp, Config::initialKi, Config::initialKd},
                         {Config::initialKp, Config::initialKi, Config::initialKd}};
    float dutyLimit = Config::initialDutyLimit;
    float rampRate = Config::initialRampRate;
    bool enabled = false;
    bool openLoop = false;
    float manualDuty[2] = {};
    uint32_t lastHeartbeat = 0;
    uint32_t revision = 0;
    int fault = 0; // 0=normal, 1=command timeout, 2=control timing, 3=encoder
} settings;

Telemetry latestTelemetry;
bool telemetryReady = false;
bool started = false;
bool validPair(float left, float right, float maximum) {
    return std::isfinite(left) && std::isfinite(right) &&
        std::fabs(left) <= maximum && std::fabs(right) <= maximum;
}
void initEncoder(int wheel) {
    pcnt_unit_config_t unitConfig = {};
    unitConfig.low_limit = -30000;
    unitConfig.high_limit = 30000;
    unitConfig.flags.accum_count = true;
    ESP_ERROR_CHECK(pcnt_new_unit(&unitConfig, &encoders[wheel]));
    pcnt_glitch_filter_config_t filter = {};
    filter.max_glitch_ns = 1000; // 1 us; units are explicitly ns in this API.
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(encoders[wheel], &filter));
    pcnt_channel_handle_t channelA, channelB;
    pcnt_chan_config_t channelConfig = {};
    channelConfig.edge_gpio_num = Config::encoderA[wheel];
    channelConfig.level_gpio_num = Config::encoderB[wheel];
    ESP_ERROR_CHECK(pcnt_new_channel(encoders[wheel], &channelConfig, &channelA));
    // Match the original Esp32PcntEncoder quadrature polarity.
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(channelA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(channelA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    channelConfig.edge_gpio_num = Config::encoderB[wheel];
    channelConfig.level_gpio_num = Config::encoderA[wheel];
    ESP_ERROR_CHECK(pcnt_new_channel(encoders[wheel], &channelConfig, &channelB));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(channelB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(channelB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoders[wheel], -30000));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoders[wheel], 30000));
    ESP_ERROR_CHECK(pcnt_unit_enable(encoders[wheel]));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(encoders[wheel]));
    ESP_ERROR_CHECK(pcnt_unit_start(encoders[wheel]));
}

void controlTask(void*) {
    PidController pid[2];
    SpeedRamp ramp[2];
    Odom::DifferentialOdometry odom(Config::wheelRadiusM, Config::wheelSeparationM);
    Odometry odometry;
    bool wasClosedLoop = false;
    uint32_t revision = UINT32_MAX;
    uint32_t previousTicks[2] = {};
    float filtered[2] = {};
    bool filterReady = false;
    for (int i = 0; i < 2; ++i) {
        int ticks;
        ESP_ERROR_CHECK(pcnt_unit_get_count(encoders[i], &ticks));
        previousTicks[i] = static_cast<uint32_t>(ticks);
    }
    int64_t previousTime = esp_timer_get_time();
    int64_t previousEncoderTime = previousTime;
    TickType_t wake = xTaskGetTickCount();
    uint32_t sequence = 0;
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(Config::controlPeriodMs));
        const int64_t now = esp_timer_get_time();
        const float dt = (now - previousTime) * 1e-6f;
        previousTime = now;
        float raw[2] = {};
        bool encoderOk = true;
        uint32_t currentTicks[2] = {};
        for (int i = 0; i < 2; ++i) {
            int ticks = 0;
            if (pcnt_unit_get_count(encoders[i], &ticks) != ESP_OK) encoderOk = false;
            currentTicks[i] = static_cast<uint32_t>(ticks);
        }
        odometry.updated = false;
        // Commit counts as a PAIR only after both reads succeed. A failed read
        // must not install a fake zero baseline or generate a pose jump later.
        const double encoderDt = (now - previousEncoderTime) * 1e-6;
        if (encoderOk && encoderDt > 0) {
            Kinematics::WheelVelocities measured;
            double speed[2] = {};
            for (int i = 0; i < 2; ++i) {
                // Unsigned subtraction handles 32-bit cumulative counter wraparound.
                const int32_t delta = static_cast<int32_t>(currentTicks[i] - previousTicks[i]);
                previousTicks[i] = currentTicks[i];
                speed[i] = delta * double(Config::metersPerTick[i]) * Config::encoderSign[i] / encoderDt;
                raw[i] = static_cast<float>(speed[i]);
                const float alpha = encoderDt / (Config::velocityFilterTau + encoderDt);
                filtered[i] = filterReady ? filtered[i] + alpha * (raw[i] - filtered[i]) : raw[i];
            }
            previousEncoderTime = now;
            filterReady = true;
            measured.left = speed[0];
            measured.right = speed[1];
            // Runs even when disabled: coasting and hand-pushed motion count.
            // A timing fault stops the motors but does not erase measured travel.
            odometry.updated = odom.update(measured, encoderDt);
            if (odometry.updated) {
                odometry.state = odom.state();
                odometry.timestampUs = static_cast<uint64_t>(now);
                odometry.sequence = sequence;
            }
        }
        Settings local;
        portENTER_CRITICAL(&stateMux);
        int fault = 0;
        if (!encoderOk) fault = 3;
        else if (dt <= 0 || dt > Config::maxControlDt) fault = 2;
        else if (settings.enabled && uint32_t(millis() - settings.lastHeartbeat) > Config::commandTimeoutMs) fault = 1;
        if (fault) {
            settings.enabled = false;
            settings.target[0] = settings.target[1] = 0;
            settings.manualDuty[0] = settings.manualDuty[1] = 0;
            settings.fault = fault;
        }
        local = settings;
        portEXIT_CRITICAL(&stateMux);
        if (revision != local.revision) {
            for (int i = 0; i < 2; ++i) {
                pid[i].updatePID(local.gains[i][0], local.gains[i][1], local.gains[i][2]);
                pid[i].setOutputMax(local.dutyLimit);
                pid[i].setIntegralMax(local.dutyLimit);
            }
            revision = local.revision;
        }
        const bool closedLoop = local.enabled && !local.openLoop;
        if (closedLoop && !wasClosedLoop) {
            // Begin at measured speed if re-enabled while wheels are still coasting.
            for (int i = 0; i < 2; ++i) ramp[i].reset(filtered[i]);
        }
        float reference[2] = {};
        float duty[2] = {};
        for (int i = 0; i < 2; ++i) {
            if (closedLoop) reference[i] = ramp[i].update(local.target[i], local.rampRate, dt);
            else ramp[i].reset(); // STOP, timeout and open-loop bypass the ramp.
            if (local.enabled && local.openLoop) {
                pid[i].reset();
                duty[i] = local.manualDuty[i];
            } else if (closedLoop && reference[i] != 0) {
                pid[i].setTarget(reference[i]);
                duty[i] = pid[i].compute(filtered[i], dt);
            } else pid[i].reset(); // zero target means no active braking
            const int bound = static_cast<int>(local.dutyLimit);
            const int command = constrain(static_cast<int>(std::lround(duty[i])), -bound, bound);
            motor.updateMotorSpeed(i, command * Config::motorSign[i]);
            duty[i] = command; // report the duty actually passed to the driver
        }
        wasClosedLoop = closedLoop;
        Telemetry frame;
        frame.sequence = sequence;
        frame.odometry = odometry;
        const float values[17] = {local.target[0], local.target[1], filtered[0], filtered[1],
            duty[0], duty[1], raw[0], raw[1], dt * 1000, local.enabled ? 1.0f : 0.0f,
            float(local.fault), float(sequence++), now * 1e-6f, local.dutyLimit,
            reference[0], reference[1], local.rampRate};
        memcpy(frame.channels, values, sizeof(values));
        portENTER_CRITICAL(&stateMux);
        latestTelemetry = frame;
        telemetryReady = true;
        portEXIT_CRITICAL(&stateMux);
        if (dt > Config::maxControlDt) wake = xTaskGetTickCount();
    }
}

} // namespace

void begin() {
    if (started) return;
    started = true;
    for (int i = 0; i < 2; ++i) {
        motor.attachMotor(i, Config::motorA[i], Config::motorB[i]);
        motor.updateMotorSpeed(i, 0);
    }
    for (int i = 0; i < 2; ++i) initEncoder(i);
    const BaseType_t created = xTaskCreatePinnedToCore(controlTask, "wheel_control", 4096, nullptr, 3, nullptr, 1);
    configASSERT(created == pdPASS);
}

bool setTargetSpeeds(float left, float right) {
    if (!validPair(left, right, Config::maxTargetSpeed)) return false;
    portENTER_CRITICAL(&stateMux);
    if (settings.openLoop) ++settings.revision;
    settings.openLoop = false;
    settings.target[0] = left;
    settings.target[1] = right;
    settings.lastHeartbeat = millis();
    portEXIT_CRITICAL(&stateMux);
    return true;
}
bool setBodyVelocity(float linear, float angular) {
    const Kinematics::DifferentialDrive model(Config::wheelRadiusM, Config::wheelSeparationM);
    Kinematics::BodyVelocity body;
    body.linear = linear;
    body.angular = angular;
    Kinematics::WheelVelocities wheels;
    if (!model.inverse(body, wheels) ||
        std::fabs(wheels.left) > Config::maxTargetSpeed ||
        std::fabs(wheels.right) > Config::maxTargetSpeed) return false;
    return setTargetSpeeds(static_cast<float>(wheels.left), static_cast<float>(wheels.right));
}
void enable() {
    portENTER_CRITICAL(&stateMux);
    if (!settings.enabled) ++settings.revision;
    settings.enabled = true;
    settings.fault = 0;
    settings.lastHeartbeat = millis();
    portEXIT_CRITICAL(&stateMux);
}
void stop() {
    portENTER_CRITICAL(&stateMux);
    settings.enabled = false;
    settings.target[0] = settings.target[1] = 0;
    settings.manualDuty[0] = settings.manualDuty[1] = 0;
    settings.openLoop = false;
    ++settings.revision;
    portEXIT_CRITICAL(&stateMux);
}
void heartbeat() {
    portENTER_CRITICAL(&stateMux);
    settings.lastHeartbeat = millis();
    portEXIT_CRITICAL(&stateMux);
}
Status getStatus() {
    Status output;
    portENTER_CRITICAL(&stateMux);
    output.enabled = settings.enabled;
    output.openLoop = settings.openLoop;
    output.fault = settings.fault;
    memcpy(output.target, settings.target, sizeof(output.target));
    memcpy(output.gains, settings.gains, sizeof(output.gains));
    output.dutyLimit = settings.dutyLimit;
    output.rampRate = settings.rampRate;
    output.telemetryReady = telemetryReady;
    output.telemetry = latestTelemetry;
    portEXIT_CRITICAL(&stateMux);
    return output;
}
bool getTelemetry(Telemetry& output) {
    portENTER_CRITICAL(&stateMux);
    const bool ready = telemetryReady;
    output = latestTelemetry;
    portEXIT_CRITICAL(&stateMux);
    return ready;
}
bool getOdometry(Odometry& output) {
    portENTER_CRITICAL(&stateMux);
    output = latestTelemetry.odometry;
    const bool ready = telemetryReady && output.timestampUs != 0;
    portEXIT_CRITICAL(&stateMux);
    return ready;
}
bool setPidGains(Wheel wheel, float kp, float ki, float kd) {
    if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) ||
        kp < 0 || kp > 10000 || ki < 0 || ki > 10000 || kd < 0 || kd > 1000) return false;
    int first = 0, last = 1;
    if (wheel == Wheel::Left) last = 0;
    else if (wheel == Wheel::Right) first = 1;
    else if (wheel != Wheel::Both) return false;
    portENTER_CRITICAL(&stateMux);
    for (int i = first; i <= last; ++i) {
        settings.gains[i][0] = kp;
        settings.gains[i][1] = ki;
        settings.gains[i][2] = kd;
    }
    ++settings.revision;
    portEXIT_CRITICAL(&stateMux);
    return true;
}
bool setDutyLimit(float percent) {
    if (!std::isfinite(percent) || percent <= 0 || percent > 100) return false;
    portENTER_CRITICAL(&stateMux);
    settings.dutyLimit = percent;
    ++settings.revision;
    portEXIT_CRITICAL(&stateMux);
    return true;
}
bool setRampRate(float rate) {
    if (!std::isfinite(rate) || rate < 0 || rate > 2) return false;
    portENTER_CRITICAL(&stateMux);
    settings.rampRate = rate;
    portEXIT_CRITICAL(&stateMux);
    return true;
}
bool setOpenLoopDuty(float left, float right) {
    if (!validPair(left, right, 100)) return false;
    portENTER_CRITICAL(&stateMux);
    settings.openLoop = true;
    settings.target[0] = settings.target[1] = 0;
    settings.manualDuty[0] = left;
    settings.manualDuty[1] = right;
    settings.lastHeartbeat = millis();
    ++settings.revision;
    portEXIT_CRITICAL(&stateMux);
    return true;
}
} // namespace WheelControl
