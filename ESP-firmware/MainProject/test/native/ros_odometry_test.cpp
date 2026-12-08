#include "RosOdometry.hpp"
#include <cassert>
#include <cstring>
#include <limits>

namespace {
void near(double actual, double expected, double epsilon = 1e-10) {
    assert(std::fabs(actual - expected) < epsilon);
}
int64_t stamp(const RosOdometry::Message& message) {
    return int64_t(message.value.header.stamp.sec) * 1000000000 + message.value.header.stamp.nanosec;
}
}
int main() {
    constexpr int64_t epoch = 1794921000123456789LL;
    RosOdometry::Message message;
    WheelControl::Status sample;
    sample.odomUpdated = true;
    sample.odomTimestampUs = 2000000;
    sample.odometry.pose.x = 1.2;
    sample.odometry.pose.y = -0.3;
    sample.odometry.pose.yaw = 3.14159265358979323846 / 2;
    sample.odometry.bodyVelocity.linear = 0.2;
    sample.odometry.bodyVelocity.angular = -0.5;
    sample.odometry.odomVelocity.x = 0;
    sample.odometry.odomVelocity.y = 0.2;
    assert(!message.update(sample, 2010000)); // Never send uptime as ROS time.
    assert(!message.synchronize(0, 2000000));
    assert(message.synchronize(epoch, 2010000));
    assert(message.update(sample, 2020000));
    assert(stamp(message) == epoch - 10000000); // Stamp is 10 ms BEFORE sync, not send time.
    assert(std::strcmp(message.value.header.frame_id.data, "odom") == 0);
    assert(std::strcmp(message.value.child_frame_id.data, "base_footprint") == 0);
    assert(message.value.header.frame_id.size == 4);
    assert(message.value.child_frame_id.size == std::strlen("base_footprint"));
    near(message.value.pose.pose.position.x, 1.2);
    near(message.value.pose.pose.position.y, -0.3);
    near(message.value.pose.pose.position.z, 0);
    near(message.value.pose.pose.orientation.z, std::sqrt(0.5));
    near(message.value.pose.pose.orientation.w, std::sqrt(0.5));
    near(message.value.twist.twist.linear.x, 0.2); // Body frame, NOT odom vx=0.
    near(message.value.twist.twist.linear.y, 0);
    near(message.value.twist.twist.angular.z, -0.5);
    for (int i = 0; i < 36; ++i) {
        near(message.value.pose.covariance[i], i % 7 == 0 ? Config::odomPoseVariance[i / 7] : 0);
        near(message.value.twist.covariance[i], i % 7 == 0 ? Config::odomTwistVariance[i / 7] : 0);
    }
    assert(!message.update(sample, 2025000)); // Do not repeat an old sample.
    sample.odomTimestampUs += 20000;
    sample.odomUpdated = false;
    assert(!message.update(sample, 2030000)); // Encoder failure.
    sample.odomUpdated = true;
    assert(!message.update(sample, 2010000)); // Future sample.
    assert(!message.update(sample, 2081000)); // Stale after even the fused look-ahead allowance.
    sample.odometry.pose.yaw = std::numeric_limits<double>::quiet_NaN();
    assert(!message.update(sample, 2030000));
    sample.odometry.pose.yaw = 0;
    sample.odometry.bodyVelocity = {}; // Stationary fresh samples still publish.
    assert(message.update(sample, 2030000));
    near(message.value.pose.pose.orientation.z, 0);
    near(message.value.pose.pose.orientation.w, 1);
    if (Config::odomHeadingMode == Config::HeadingMode::Fused) {
        // Rate describes the change between the two transmitted pose stamps.
        near(message.value.twist.twist.angular.z, -3.14159265358979323846 / 0.04);
    }

    const int64_t previous = stamp(message);
    // Clock correction backwards must not emit decreasing ROS timestamps.
    assert(message.synchronize(epoch - 1000000000, 2030000));
    sample.odomTimestampUs = 2040000;
    assert(!message.update(sample, 2050000));
    assert(stamp(message) == previous);
    assert(message.synchronize(epoch + 40000000, 2050000));
    assert(message.update(sample, 2050000));
    assert(stamp(message) > previous);

    message.resetClock(); // Reconnecting requires a fresh successful Agent sync.
    sample.odomTimestampUs += 20000;
    assert(!message.update(sample, 2070000));
    assert(message.synchronize(epoch + 60000000, 2070000));
    assert(message.update(sample, 2070000));
    const uint64_t expiredUs = 2070000 + uint64_t(Config::timeSyncMaxAgeMs) * 1000 + 1;
    sample.odomTimestampUs = expiredUs;
    assert(!message.update(sample, expiredUs)); // Old sync cannot be used indefinitely.
    assert(message.synchronize(epoch + int64_t(expiredUs - 2010000) * 1000, expiredUs));
    assert(message.update(sample, expiredUs));
}
