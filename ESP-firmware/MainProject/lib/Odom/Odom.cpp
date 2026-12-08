#include "Odom.hpp"
#include <cmath>

namespace Odom {
bool GyroHistory::update(double angular, uint64_t stamp) {
    if (stamp == 0 || !std::isfinite(angular)) return false;
    Sample sample;
    sample.stamp = stamp;
    sample.angular = angular;
    if (count_ != 0) {
        const auto& previous = samples_[(next_ + capacity - 1) % capacity];
        if (stamp <= previous.stamp) return false;
        const auto gap = stamp - previous.stamp;
        sample.segment = previous.segment;
        if (gap <= maxFusionGyroGapUs) {
            sample.integrated = previous.integrated + 0.5e-6 * gap * (previous.angular + angular);
        } else {
            ++sample.segment;
        }
    }
    samples_[next_] = sample;
    next_ = (next_ + 1) % capacity;
    if (count_ < capacity) ++count_;
    return true;
}

bool GyroHistory::angleAt(uint64_t stamp, double& angle, uint32_t& segment) const {
    const Sample* later = nullptr;
    for (unsigned i = 0; i < count_; ++i) {
        const auto& sample = samples_[(next_ + capacity - 1 - i) % capacity];
        if (sample.stamp == stamp) {
            angle = sample.integrated;
            segment = sample.segment;
            return true;
        }
        if (sample.stamp < stamp) {
            if (!later || sample.segment != later->segment) return false;
            const auto elapsed = stamp - sample.stamp;
            const double edge = sample.angular + (later->angular - sample.angular) *
                (double(elapsed) / (later->stamp - sample.stamp));
            angle = sample.integrated + 0.5e-6 * elapsed * (sample.angular + edge);
            segment = sample.segment;
            return true;
        }
        later = &sample;
    }
    return false;
}

bool GyroHistory::averageRate(uint64_t left, uint64_t right, double& rate) const {
    double startAngle, endAngle;
    uint32_t startSegment, endSegment;
    if (right <= left || right - left > maxFusionIntervalUs
        || !angleAt(left, startAngle, startSegment) || !angleAt(right, endAngle, endSegment)
        || startSegment != endSegment) return false;
    rate = (endAngle - startAngle) / ((right - left) * 1e-6);
    return std::isfinite(rate);
}

double fuseYawRate(double encoder, double gyro, double alphaMin, double alphaMax, double omega0) {
    const double speed = std::fabs(gyro);
    const double alpha = alphaMin + (alphaMax - alphaMin) * speed / (speed + omega0);
    return (1 - alpha) * encoder + alpha * gyro;
}

bool GyroHeading::update(double angular, uint64_t timestampUs) {
    if (!std::isfinite(angular) || timestampUs <= state_.timestampUs) return false;
    if (state_.freshAt(timestampUs)) {
        const double dt = (timestampUs - state_.timestampUs) * 1e-6;
        const double yaw = state_.yaw + (0.5 * state_.angular + 0.5 * angular) * dt;
        if (!std::isfinite(yaw)) return false;
        state_.yaw = yaw;
    }
    state_.angular = angular;
    state_.timestampUs = timestampUs;
    return true;
}

bool DifferentialOdometry::update(double linear, const Heading& heading, double dt) {
    if (!std::isfinite(dt) || dt <= 0 || !std::isfinite(heading.yaw)) return false;
    State next = state_;
    next.bodyVelocity.linear = linear;
    next.bodyVelocity.angular = heading.angular;
    const double midpointYaw = 0.5 * previousYaw_ + 0.5 * heading.yaw;
    Kinematics::OdomVelocity midpointVelocity;
    if (!Kinematics::DifferentialDrive::toOdom(next.bodyVelocity, midpointYaw,
                                             midpointVelocity)) return false;
    next.pose.x += midpointVelocity.x * dt;
    next.pose.y += midpointVelocity.y * dt;
    if (!std::isfinite(next.pose.x) || !std::isfinite(next.pose.y)) return false;
    constexpr double pi = 3.14159265358979323846;
    next.pose.yaw = std::remainder(heading.yaw, 2 * pi);
    if (next.pose.yaw >= pi) next.pose.yaw -= 2 * pi;
    Kinematics::DifferentialDrive::toOdom(next.bodyVelocity, next.pose.yaw, next.odomVelocity);
    next.dt = dt;
    previousYaw_ = heading.yaw;
    state_ = next;
    return true;
}

bool DifferentialOdometry::update(const Kinematics::BodyVelocity& measured, double dt) {
    Heading heading;
    heading.yaw = previousYaw_ + measured.angular * dt;
    heading.angular = measured.angular;
    return update(measured.linear, heading, dt);
}
} // namespace Odom
