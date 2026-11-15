#ifndef __PID_CONTROLLER_HPP__
#define __PID_CONTROLLER_HPP__

class PidController {
public:
    PidController(float kp, float ki, float kd);

    void setTarget(float target);

    void updatePID(float kp, float ki, float kd);
    void setOutputMax(float output_max);
    void setIntegralMax(float integral_max);

    float compute(float current_value, float dt);
    void reset();

private:
    // fixed parameters
    float kp_;
    float ki_;
    float kd_;
    float output_max_;
    float integral_max_ = 2500;
    
    // state variables
    float target_;
    float current_error_;
    float previous_error_;
    float difference_error_;
    float integral_error_;
};

#endif // __PID_CONTROLLER_HPP__