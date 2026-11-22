#pragma once

// Input/target: wheel linear velocity (m/s). Output: signed PWM duty (%).
// dt is in seconds. The class has no Arduino dependencies for host testing.
class PidController {
public:
    PidController(float kp = 0, float ki = 0, float kd = 0);
    void setTarget(float target);
    void updatePID(float kp, float ki, float kd);
    void setOutputMax(float output_max);
    // Limit of the integral contribution, in duty percentage points.
    void setIntegralMax(float integral_max);
    float compute(float current_value, float dt);
    void reset();

private:
    float kp_, ki_, kd_;
    float output_max_ = 100;
    float integral_max_ = 100;
    float target_ = 0;
    float integral_ = 0;
    float previous_measurement_ = 0;
    bool have_previous_ = false;
};
