#pragma once
#include "Kinematics.hpp"

namespace Odom {
struct Pose {
    double x = 0;   // m
    double y = 0;   // m
    double yaw = 0; // rad, [-pi, pi)
};
struct State {
    Pose pose;
    Kinematics::BodyVelocity bodyVelocity;
    Kinematics::OdomVelocity odomVelocity; // evaluated at the current pose.yaw
    double dt = 0; // last successful encoder sampling interval, s
};

// Single-owner integrator. Origin is the wheel midpoint at construction;
// initial heading defines odom +x. Reboot starts a new odom frame.
class DifferentialOdometry {
public:
    DifferentialOdometry(double wheelRadiusM, double wheelSeparationM);
    // Forward Euler using the PREVIOUS heading, as in the notebook.
    // Use measured, unfiltered wheel velocities, never the commanded speeds.
    // Invalid samples leave the whole state unchanged.
    bool update(const Kinematics::WheelVelocities& measured, double dt);
    const State& state() const { return state_; }
private:
    Kinematics::DifferentialDrive model_;
    State state_;
};
} // namespace Odom
