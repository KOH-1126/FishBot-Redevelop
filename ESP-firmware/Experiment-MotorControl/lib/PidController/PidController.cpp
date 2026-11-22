#include "PidController.hpp"
#include <cmath>

namespace {
float limit(float value, float bound) {
    return value > bound ? bound : (value < -bound ? -bound : value);
}
}
PidController::PidController(float kp, float ki, float kd) : kp_(kp), ki_(ki), kd_(kd) {}
void PidController::setTarget(float target) { target_ = target; }
void PidController::updatePID(float kp, float ki, float kd) {
    kp_ = kp; ki_ = ki; kd_ = kd;
    reset();
}
void PidController::setOutputMax(float value) { output_max_ = std::fabs(value); }
void PidController::setIntegralMax(float value) { integral_max_ = std::fabs(value); }
void PidController::reset() {
    integral_ = 0;
    previous_measurement_ = 0;
    have_previous_ = false;
}
float PidController::compute(float measurement, float dt) {
    if (!std::isfinite(measurement) || !std::isfinite(target_) ||
        !std::isfinite(dt) || dt <= 0) {
        reset();
        return 0;
    }
    const float error = target_ - measurement;
    // Differentiate the measurement to avoid a derivative kick on target steps.
    const float derivative = have_previous_ ? -kd_ * (measurement - previous_measurement_) / dt : 0;
    previous_measurement_ = measurement;
    have_previous_ = true;
    const float candidate = limit(integral_ + ki_ * error * dt, integral_max_);
    const float candidate_output = kp_ * error + candidate + derivative;
    // Conditional integration: allow integration when unsaturated or unwinding.
    if ((candidate_output <= output_max_ && candidate_output >= -output_max_) ||
        (candidate_output > output_max_ && error < 0) ||
        (candidate_output < -output_max_ && error > 0)) {
        integral_ = candidate;
    }
    return limit(kp_ * error + integral_ + derivative, output_max_);
}
