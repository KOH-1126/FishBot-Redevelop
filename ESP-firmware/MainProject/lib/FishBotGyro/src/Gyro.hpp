#pragma once

#include <stdint.h>

namespace Gyro {
struct Sample {
    int64_t timeUs;
    int16_t counts[3];
    double radiansPerSecondPerCount;
};

void begin();
bool poll(Sample &sample);
}
