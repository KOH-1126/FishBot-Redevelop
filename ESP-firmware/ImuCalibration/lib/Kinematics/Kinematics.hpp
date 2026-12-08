#pragma once

// SI units; +x forward, +y left, +yaw counterclockwise. No hardware/RTOS dependency.
namespace Kinematics {
struct WheelVelocities {
    double left = 0;  // m/s at wheel rim (rad/s for conversion helpers)
    double right = 0;
};
struct BodyVelocity {
    double linear = 0;  // body x, m/s; body y is constrained to zero
    double angular = 0; // rad/s
};
struct OdomVelocity {
    double x = 0; // m/s in odom
    double y = 0;
    double angular = 0;
};

class DifferentialDrive {
public:
    DifferentialDrive(double wheelRadiusM, double wheelSeparationM);
    bool valid() const;
    // All operations reject invalid geometry/non-finite inputs without changing output.
    bool forward(const WheelVelocities& wheels, BodyVelocity& output) const;
    bool inverse(const BodyVelocity& body, WheelVelocities& output) const;
    bool angularToLinear(const WheelVelocities& radPerSec, WheelVelocities& mps) const;
    bool linearToAngular(const WheelVelocities& mps, WheelVelocities& radPerSec) const;
    static bool toOdom(const BodyVelocity& body, double yaw, OdomVelocity& output);
private:
    double radius_;
    double separation_;
};
} // namespace Kinematics
