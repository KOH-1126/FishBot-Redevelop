#pragma once
#include <cmath>

// Linear-velocity reference limiter. rate: m/s^2, dt: seconds.
// rate=0 is an explicit bypass for comparison tests. STOP/fault use reset().
class SpeedRamp {
public:
    void reset(float value = 0) { value_ = std::isfinite(value) ? value : 0; }
    float value() const { return value_; }
    float update(float target, float rate, float dt) {
        if (!std::isfinite(target) || !std::isfinite(rate) || rate < 0 ||
            !std::isfinite(dt) || dt <= 0) return value_;
        if (rate == 0) return value_ = target;
        const float step = rate * dt;
        const float delta = target - value_;
        if (delta > step) value_ += step;
        else if (delta < -step) value_ -= step;
        else value_ = target;
        return value_;
    }
private:
    float value_ = 0;
};
