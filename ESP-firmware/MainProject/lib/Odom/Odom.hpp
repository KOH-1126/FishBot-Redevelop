#pragma once
#include <cstdint>
#include "Kinematics.hpp"

namespace Odom {
constexpr uint64_t maxGyroGapUs = 50000; // IMU-only compatibility mode.
constexpr uint64_t maxFusionGyroGapUs = 55000;
constexpr uint64_t maxFusionIntervalUs = 160000;

class GyroHistory {
public:
    bool update(double angular, uint64_t stamp);
    bool averageRate(uint64_t left, uint64_t right, double& rate) const;
private:
    struct Sample {
        uint64_t stamp = 0;
        double angular = 0;
        double integrated = 0;
        uint32_t segment = 0;
    };
    static constexpr unsigned capacity = 32;
    Sample samples_[capacity];
    unsigned count_ = 0, next_ = 0;

    bool angleAt(uint64_t stamp, double& angle, uint32_t& segment) const;
};

double fuseYawRate(double encoder, double gyro, double alphaMin, double alphaMax, double omega0);

struct Heading {
    double yaw = 0; // Continuous angle in rad since the first gyro sample.
    double angular = 0; // Latest calibrated body Z angular velocity, rad/s.
    uint64_t timestampUs = 0;

    bool freshAt(uint64_t nowUs) const {
        return timestampUs != 0 && timestampUs <= nowUs && nowUs - timestampUs <= maxGyroGapUs;
    }
};

class GyroHeading {
public:
    bool update(double angular, uint64_t timestampUs);
    const Heading& state() const { return state_; }
private:
    Heading state_;
};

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
    // Project forward displacement at the midpoint of the two headings.
    bool update(double linear, const Heading& heading, double dt);
    // Integrate wheel-derived angular velocity over the encoder sampling interval.
    bool update(const Kinematics::BodyVelocity& measured, double dt);
    const State& state() const { return state_; }
private:
    double previousYaw_ = 0;
    State state_;
};
} // namespace Odom
