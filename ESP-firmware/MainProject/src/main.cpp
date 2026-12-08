#include <Arduino.h>
#include "RobotConfig.hpp"
#include "WheelControl.hpp"
#include "MicroRos.hpp"

void setup() {
    Serial.begin(115200);
    switch (Config::odomHeadingMode) {
    case Config::HeadingMode::Encoder: Serial.println("Odometry heading source: wheel encoders"); break;
    case Config::HeadingMode::Imu: Serial.println("Odometry heading source: IMU"); break;
    case Config::HeadingMode::Fused:
        Serial.printf("Odometry heading source: on-board encoder/IMU fusion (%.6f / %.6f / %.3f)\n",
                      Config::yawAlphaMin, Config::yawAlphaMax, Config::yawOmega0RadS);
        break;
    }
    WheelControl::begin(); // 上电保持零输出；控制任务独立于 Wi-Fi/Agent。
    MicroRos::begin();
}

void loop() {
    MicroRos::update();
}
