#include "Odom.hpp"
#include <cmath>

namespace Odom {
DifferentialOdometry::DifferentialOdometry(double radius, double separation)
    : model_(radius, separation) {}
bool DifferentialOdometry::update(const Kinematics::WheelVelocities& measured, double dt) {
    if (!std::isfinite(dt) || dt <= 0) return false;
    State next = state_;
    if (!model_.forward(measured, next.bodyVelocity)) return false;
    const double deltaYaw = next.bodyVelocity.angular * dt;
    const double midpointYaw = state_.pose.yaw + 0.5 * deltaYaw;
    Kinematics::OdomVelocity midpointVelocity;
    if (!Kinematics::DifferentialDrive::toOdom(next.bodyVelocity, midpointYaw,
                                             midpointVelocity)) return false;
    next.pose.x += midpointVelocity.x * dt;
    next.pose.y += midpointVelocity.y * dt;
    const double yaw = state_.pose.yaw + deltaYaw;
    if (!std::isfinite(next.pose.x) || !std::isfinite(next.pose.y) || !std::isfinite(yaw)) return false;
    constexpr double pi = 3.14159265358979323846;
    next.pose.yaw = std::remainder(yaw, 2 * pi);
    if (next.pose.yaw >= pi) next.pose.yaw -= 2 * pi;
    Kinematics::DifferentialDrive::toOdom(next.bodyVelocity, next.pose.yaw, next.odomVelocity);
    next.dt = dt;
    state_ = next;
    return true;
}
} // namespace Odom
