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

namespace WheelControl {
namespace {
Esp32McpwmMotor motor;
const Kinematics::DifferentialDrive driveModel(Config::wheelRadiusM, Config::wheelSeparationM);
pcnt_unit_handle_t encoders[2] = {};
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
struct Command {
    float target[2] = {};
    bool enabled = false;
    uint32_t receivedMs = 0;
    Fault fault = Fault::None;
} command;
Status status;
Odom::Heading imuHeading;
Odom::GyroHistory gyroHistory;
bool started = false;

void clearCommand(Fault fault = Fault::None) {
    command = {};
    command.fault = fault;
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
    Odom::DifferentialOdometry odom;
    Status frame;
    Kinematics::BodyVelocity pending;
    uint64_t pendingStart = 0, pendingEnd = 0;
    bool wasClosedLoop = false;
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
    for (auto& controller : pid) {
        controller.updatePID(Config::initialKp, Config::initialKi, Config::initialKd);
        controller.setOutputMax(Config::initialDutyLimit);
        controller.setIntegralMax(Config::initialDutyLimit);
    }
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(Config::controlPeriodMs));
        Odom::Heading heading;
        if (Config::odomHeadingMode == Config::HeadingMode::Imu) {
            // Snapshot the gyro before taking the encoder sample timestamp.
            portENTER_CRITICAL(&stateMux);
            heading = imuHeading;
            portEXIT_CRITICAL(&stateMux);
        }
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
        frame.odomUpdated = false;
        if (Config::odomHeadingMode == Config::HeadingMode::Fused && pendingEnd != 0) {
            // One control period of look-ahead brackets the previous wheel interval
            // with actual gyro samples without waiting inside the motor task.
            double gyroRate;
            portENTER_CRITICAL(&stateMux);
            const bool matched = gyroHistory.averageRate(pendingStart, pendingEnd, gyroRate);
            portEXIT_CRITICAL(&stateMux);
            if (matched) {
                pending.angular = Odom::fuseYawRate(pending.angular, gyroRate,
                    Config::yawAlphaMin, Config::yawAlphaMax, Config::yawOmega0RadS);
            }
            frame.odomUpdated = odom.update(pending, (pendingEnd - pendingStart) * 1e-6);
            if (frame.odomUpdated) {
                frame.odometry = odom.state();
                frame.odomTimestampUs = pendingEnd;
            }
            pendingEnd = 0;
        }
        // Commit counts as a PAIR only after both reads succeed. A failed read
        // must not install a fake zero baseline or generate a pose jump later.
        const double encoderDt = (now - previousEncoderTime) * 1e-6;
        if (encoderOk && encoderDt > 0) {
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
            const auto encoderStart = previousEncoderTime;
            previousEncoderTime = now;
            filterReady = true;
            // Runs even when disabled: coasting and hand-pushed motion count.
            // A timing fault stops the motors but does not erase measured travel.
            Kinematics::WheelVelocities wheels;
            wheels.left = speed[0];
            wheels.right = speed[1];
            Kinematics::BodyVelocity measured;
            if (driveModel.forward(wheels, measured)) {
                if (Config::odomHeadingMode == Config::HeadingMode::Fused) {
                    pending = measured;
                    pendingStart = static_cast<uint64_t>(encoderStart);
                    pendingEnd = static_cast<uint64_t>(now);
                } else {
                    if (Config::odomHeadingMode == Config::HeadingMode::Imu) {
                        frame.odomUpdated = heading.freshAt(static_cast<uint64_t>(now)) &&
                            odom.update(measured.linear, heading, encoderDt);
                    } else {
                        frame.odomUpdated = odom.update(measured, encoderDt);
                    }
                    if (frame.odomUpdated) {
                        frame.odometry = odom.state();
                        frame.odomTimestampUs = static_cast<uint64_t>(now);
                    }
                }
            }
        }
        Command local;
        portENTER_CRITICAL(&stateMux);
        if (!encoderOk) clearCommand(Fault::Encoder);
        else if (dt <= 0 || dt > Config::maxControlDt) clearCommand(Fault::ControlTiming);
        else if (command.enabled && uint32_t(millis() - command.receivedMs) >= Config::commandTimeoutMs)
            clearCommand(Fault::CommandTimeout);
        local = command;
        portEXIT_CRITICAL(&stateMux);

        // 新命令恢复运动时从实测速度开始；停车/故障则清空斜坡和积分。
        if (local.enabled && !wasClosedLoop) {
            for (int i = 0; i < 2; ++i) {
                ramp[i].reset(filtered[i]);
                pid[i].reset();
            }
        }
        for (int i = 0; i < 2; ++i) {
            float reference = 0, duty = 0;
            if (local.enabled) {
                reference = ramp[i].update(local.target[i], Config::initialRampRate, dt);
                if (reference != 0) {
                    pid[i].setTarget(reference);
                    duty = pid[i].compute(filtered[i], dt);
                } else pid[i].reset();
            } else {
                ramp[i].reset();
                pid[i].reset();
            }
            const int bound = static_cast<int>(Config::initialDutyLimit);
            const int output = constrain(static_cast<int>(std::lround(duty)), -bound, bound);
            motor.updateMotorSpeed(i, output * Config::motorSign[i]);
            frame.target[i] = local.target[i];
            frame.reference[i] = reference;
            frame.measured[i] = filtered[i];
            frame.duty[i] = output;
        }
        wasClosedLoop = local.enabled;
        frame.enabled = local.enabled;
        frame.fault = local.fault;
        portENTER_CRITICAL(&stateMux);
        status = frame;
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

bool setBodyVelocity(double v, double w) {
    Kinematics::BodyVelocity body;
    body.linear = v;
    body.angular = w;
    Kinematics::WheelVelocities wheels;
    const bool valid = driveModel.inverse(body, wheels) &&
        std::fabs(wheels.left) <= Config::maxTargetSpeed &&
        std::fabs(wheels.right) <= Config::maxTargetSpeed;
    portENTER_CRITICAL(&stateMux);
    if (!valid || (v == 0 && w == 0)) clearCommand();
    else {
        command.target[0] = static_cast<float>(wheels.left);
        command.target[1] = static_cast<float>(wheels.right);
        command.receivedMs = millis();
        command.enabled = true;
        command.fault = Fault::None;
    }
    portEXIT_CRITICAL(&stateMux);
    return valid;
}
void stop() {
    portENTER_CRITICAL(&stateMux);
    clearCommand();
    portEXIT_CRITICAL(&stateMux);
}
void updateGyro(double angularZ, uint64_t timestampUs) {
    if (Config::odomHeadingMode == Config::HeadingMode::Fused) {
        portENTER_CRITICAL(&stateMux);
        gyroHistory.update(angularZ, timestampUs);
        portEXIT_CRITICAL(&stateMux);
        return;
    }
    static Odom::GyroHeading gyro;
    if (!gyro.update(angularZ, timestampUs)) return;
    portENTER_CRITICAL(&stateMux);
    imuHeading = gyro.state();
    portEXIT_CRITICAL(&stateMux);
}
Status getStatus() {
    portENTER_CRITICAL(&stateMux);
    const Status snapshot = status;
    portEXIT_CRITICAL(&stateMux);
    return snapshot;
}
} // namespace WheelControl
