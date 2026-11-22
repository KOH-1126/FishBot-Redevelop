#include "Kinematics.hpp"
#include <cmath>

namespace Kinematics {
namespace {
bool finite(const WheelVelocities& wheels) {
    return std::isfinite(wheels.left) && std::isfinite(wheels.right);
}
bool finite(const BodyVelocity& body) {
    return std::isfinite(body.linear) && std::isfinite(body.angular);
}
}
DifferentialDrive::DifferentialDrive(double radius, double separation)
    : radius_(radius), separation_(separation) {}
bool DifferentialDrive::valid() const {
    return std::isfinite(radius_) && radius_ > 0 &&
           std::isfinite(separation_) && separation_ > 0;
}
bool DifferentialDrive::forward(const WheelVelocities& wheels, BodyVelocity& output) const {
    if (!valid() || !finite(wheels)) return false;
    BodyVelocity result;
    result.linear = wheels.left * 0.5 + wheels.right * 0.5;
    result.angular = (wheels.right - wheels.left) / separation_;
    if (!finite(result)) return false;
    output = result;
    return true;
}
bool DifferentialDrive::inverse(const BodyVelocity& body, WheelVelocities& output) const {
    if (!valid() || !finite(body)) return false;
    WheelVelocities result;
    result.left = body.linear - separation_ * 0.5 * body.angular;
    result.right = body.linear + separation_ * 0.5 * body.angular;
    if (!finite(result)) return false;
    output = result;
    return true;
}
bool DifferentialDrive::angularToLinear(const WheelVelocities& input, WheelVelocities& output) const {
    if (!valid() || !finite(input)) return false;
    WheelVelocities result;
    result.left = input.left * radius_;
    result.right = input.right * radius_;
    if (!finite(result)) return false;
    output = result;
    return true;
}
bool DifferentialDrive::linearToAngular(const WheelVelocities& input, WheelVelocities& output) const {
    if (!valid() || !finite(input)) return false;
    WheelVelocities result;
    result.left = input.left / radius_;
    result.right = input.right / radius_;
    if (!finite(result)) return false;
    output = result;
    return true;
}
bool DifferentialDrive::toOdom(const BodyVelocity& body, double yaw, OdomVelocity& output) {
    if (!finite(body) || !std::isfinite(yaw)) return false;
    OdomVelocity result;
    result.x = body.linear * std::cos(yaw);
    result.y = body.linear * std::sin(yaw);
    result.angular = body.angular;
    output = result;
    return true;
}
} // namespace Kinematics
