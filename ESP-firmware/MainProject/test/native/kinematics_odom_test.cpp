#include "Kinematics.hpp"
#include "Odom.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

namespace {
constexpr double pi = 3.14159265358979323846;
void near(double actual, double expected, double tolerance = 1e-10) {
    assert(std::fabs(actual - expected) < tolerance);
}
Kinematics::WheelVelocities wheels(double left, double right) {
    Kinematics::WheelVelocities result;
    result.left = left;
    result.right = right;
    return result;
}
Kinematics::BodyVelocity body(double linear, double angular) {
    Kinematics::BodyVelocity result;
    result.linear = linear;
    result.angular = angular;
    return result;
}
Odom::Heading heading(double yaw, double angular = 0) {
    Odom::Heading result;
    result.yaw = yaw;
    result.angular = angular;
    return result;
}
}

int main() {
    Odom::GyroHistory gyroHistory;
    for (uint64_t stamp = 10000; stamp <= 70000; stamp += 10000)
        assert(gyroHistory.update(0.2 + 2e-5 * (stamp - 10000), stamp));
    assert(!gyroHistory.update(1.0, 70000));
    double average;
    assert(gyroHistory.averageRate(15000, 45000, average));
    near(average, 0.6);
    assert(gyroHistory.averageRate(45000, 65000, average));
    near(average, 1.1);
    assert(gyroHistory.update(0.5, 140000));
    assert(!gyroHistory.averageRate(65000, 140000, average));
    assert(!gyroHistory.averageRate(140000, 145000, average));
    assert(gyroHistory.update(0.7, 150000));
    assert(gyroHistory.averageRate(140000, 150000, average));
    near(average, 0.6);
    for (uint64_t stamp = 160000; stamp < 550000; stamp += 10000)
        assert(gyroHistory.update(0.7, stamp));
    assert(!gyroHistory.averageRate(140000, 150000, average));
    assert(gyroHistory.averageRate(520000, 540000, average));
    near(average, 0.7);
    near(Odom::fuseYawRate(0.2, 0.8, 0.1, 0.9, 0.8), 0.5);

    const Kinematics::DifferentialDrive model(0.0325, 0.174);
    assert(model.valid());
    Kinematics::BodyVelocity velocity;
    Kinematics::WheelVelocities target, angular;
    assert(model.forward(wheels(0.2, 0.2), velocity));
    near(velocity.linear, 0.2);
    near(velocity.angular, 0);
    // Right faster than left -> counterclockwise. These are rim speeds, not rad/s.
    assert(model.forward(wheels(-0.087, 0.087), velocity));
    near(velocity.linear, 0);
    near(velocity.angular, 1);
    assert(model.inverse(body(0.1, 1), target));
    near(target.left, 0.013);
    near(target.right, 0.187);
    assert(model.linearToAngular(target, angular));
    near(angular.left, 0.013 / 0.0325);
    Kinematics::WheelVelocities recovered;
    assert(model.angularToLinear(angular, recovered));
    near(recovered.left, target.left);
    near(recovered.right, target.right);
    for (double v : {-0.3, 0.0, 0.3}) {
        for (double w : {-2.0, 0.0, 2.0}) {
            assert(model.inverse(body(v, w), target));
            assert(model.forward(target, velocity));
            near(velocity.linear, v);
            near(velocity.angular, w);
        }
    }
    Kinematics::OdomVelocity world;
    assert(Kinematics::DifferentialDrive::toOdom(body(0.2, 1), pi / 2, world));
    near(world.x, 0);
    near(world.y, 0.2);
    near(world.angular, 1);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const Kinematics::DifferentialDrive badRadius(0, 0.174), badTrack(0.0325, nan);
    assert(!badRadius.valid() && !badTrack.valid());
    target = wheels(1, 2);
    assert(!badRadius.inverse(body(0.1, 0), target));
    assert(!model.inverse(body(nan, 0), target));
    assert(!model.inverse(body(0, inf), target));
    near(target.left, 1);
    near(target.right, 2);
    assert(!badTrack.forward(target, velocity));
    assert(!model.forward(wheels(nan, 0), velocity));
    assert(!Kinematics::DifferentialDrive::toOdom(body(1, 0), nan, world));

    Odom::GyroHeading gyro;
    assert(!gyro.state().freshAt(3000));
    assert(!gyro.update(1, 0));
    assert(gyro.update(1, 3000));
    near(gyro.state().yaw, 0);
    assert(gyro.update(3, 15000));
    assert(gyro.update(-1, 22000));
    near(gyro.state().yaw, 0.031);
    near(gyro.state().angular, -1);
    assert(!gyro.update(nan, 23000));
    assert(!gyro.update(2, 22000));
    assert(!gyro.update(2, 21000));
    assert(!gyro.state().freshAt(21000));
    assert(gyro.state().freshAt(72000));
    assert(!gyro.state().freshAt(72001));
    assert(gyro.update(-2, 82000)); // Keep yaw through a gap and resume from the new rate.
    near(gyro.state().yaw, 0.031);
    assert(gyro.update(-2, 92000));
    near(gyro.state().yaw, 0.011);

    Odom::DifferentialOdometry odom;
    near(odom.state().pose.x, 0);
    near(odom.state().pose.y, 0);
    near(odom.state().pose.yaw, 0);
    // 1 m forward, then back, at the same 20 ms sampling used by PID.
    for (int i = 0; i < 250; ++i) assert(odom.update(0.2, heading(0), 0.02));
    near(odom.state().pose.x, 1);
    near(odom.state().pose.y, 0);
    for (int i = 0; i < 250; ++i) assert(odom.update(-0.2, heading(0), 0.02));
    near(odom.state().pose.x, 0);
    // Rotate in place by 90 degrees, then body-forward must move along odom +y.
    assert(odom.update(0, heading(pi / 2, pi / 4), 0.02));
    near(odom.state().pose.yaw, pi / 2);
    near(odom.state().pose.x, 0);
    for (int i = 0; i < 250; ++i) assert(odom.update(0.2, heading(pi / 2), 0.02));
    near(odom.state().pose.x, 0);
    near(odom.state().pose.y, 1);
    near(odom.state().odomVelocity.x, 0);
    near(odom.state().odomVelocity.y, 0.2);
    // A stopped sample does not move the pose; invalid samples cannot poison it.
    assert(odom.update(0, heading(pi / 2), 0.02));
    const Odom::State before = odom.state();
    assert(!odom.update(1, heading(0), 0));
    assert(!odom.update(1, heading(0), -0.02));
    assert(!odom.update(1, heading(0), nan));
    assert(!odom.update(1, heading(0), inf));
    assert(!odom.update(nan, heading(0), 0.02));
    assert(!odom.update(1, heading(0, inf), 0.02));
    assert(!odom.update(1, heading(nan), 0.02));
    near(odom.state().pose.x, before.pose.x);
    near(odom.state().pose.y, before.pose.y);
    near(odom.state().pose.yaw, before.pose.yaw);
    near(odom.state().bodyVelocity.linear, 0);
    near(odom.state().dt, before.dt);

    // Quarter circle: compare midpoint integration with the analytic arc endpoint.
    Odom::DifferentialOdometry arc;
    const double step = pi / 2 / 100;
    for (int i = 1; i <= 100; ++i) assert(arc.update(0.2, heading(i * step, 1), step));
    near(arc.state().pose.x, 0.2, 0.000003);
    near(arc.state().pose.y, 0.2, 0.000003);
    near(arc.state().pose.yaw, pi / 2);
    near(arc.state().odomVelocity.x, 0);
    near(arc.state().odomVelocity.y, 0.2);
    // A curved step projects displacement at half the heading increment.
    Odom::DifferentialOdometry firstStep;
    assert(firstStep.update(0.2, heading(0.02, 1), 0.02));
    near(firstStep.state().pose.x, 0.004 * std::cos(0.01));
    near(firstStep.state().pose.y, 0.004 * std::sin(0.01));
    near(firstStep.state().pose.yaw, 0.02);
    // Timing jitter uses measured dt; a gap retains total encoder displacement.
    Odom::DifferentialOdometry jitter;
    for (double dt : {0.018, 0.022, 0.020, 0.080}) assert(jitter.update(0.2, heading(0), dt));
    near(jitter.state().pose.x, 0.028);
    // Long turns stay bounded and preserve clockwise sign across +/-pi.
    Odom::DifferentialOdometry wrap;
    for (int i = 1; i <= 1000; ++i) {
        assert(wrap.update(0, heading(i * -0.02, -1), 0.02));
        assert(wrap.state().pose.yaw >= -pi && wrap.state().pose.yaw < pi);
    }
    near(wrap.state().pose.yaw, std::remainder(-20.0, 2 * pi));
    near(wrap.state().pose.x, 0);
    near(wrap.state().pose.y, 0);
}
