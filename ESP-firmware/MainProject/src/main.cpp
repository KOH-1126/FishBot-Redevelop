#include <Arduino.h>
#include "WheelControl.hpp"
#include "MicroRos.hpp"

void setup() {
    Serial.begin(115200);
    WheelControl::begin(); // 上电保持零输出；控制任务独立于 Wi-Fi/Agent。
    MicroRos::begin();
}

void loop() {
    MicroRos::update();
}
