#include <Arduino.h>

#include "Gyro.hpp"

void setup() {
    Serial.begin(115200);
    Gyro::begin();
    Serial.println("time_s,gx_raw,gy_raw,gz_raw,gx_rad_s,gy_rad_s,gz_rad_s");
}

void loop() {
    Gyro::Sample sample;
    if (Gyro::poll(sample)) {
        const auto &counts = sample.counts;
        const double scale = sample.radiansPerSecondPerCount;
        Serial.printf("%.6f,%d,%d,%d,%.8f,%.8f,%.8f\n", sample.timeUs / 1000000.0,
                      counts[0], counts[1], counts[2],
                      counts[0] * scale, counts[1] * scale, counts[2] * scale);
    }
    delay(1);
}
