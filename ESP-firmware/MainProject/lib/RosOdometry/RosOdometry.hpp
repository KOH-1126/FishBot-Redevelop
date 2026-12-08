#pragma once
#include <cmath>
#include <cstdint>
#include <nav_msgs/msg/odometry.h>
#include "RobotConfig.hpp"
#include "WheelControl.hpp"

namespace RosOdometry {
// 将控制任务快照封装成 ROS 消息；不访问网络，也不影响积分或电机控制。
class Message {
public:
    nav_msgs__msg__Odometry value{};

    Message() {
        // 字符串由本对象固定缓冲区持有，不逐帧分配，也不调用 ROS 消息 fini。
        value.header.frame_id = {odomFrame_, sizeof(odomFrame_) - 1, sizeof(odomFrame_)};
        value.child_frame_id = {baseFrame_, sizeof(baseFrame_) - 1, sizeof(baseFrame_)};
        value.pose.pose.orientation.w = 1;
        for (int i = 0; i < 6; ++i) {
            value.pose.covariance[i * 7] = Config::odomPoseVariance[i];
            value.twist.covariance[i * 7] = Config::odomTwistVariance[i];
        }
    }
    Message(const Message&) = delete;
    Message& operator=(const Message&) = delete;

    bool hasTimeReference() const { return clockReady_; }
    void resetClock() { clockReady_ = false; } // 会话重建必须重新校时；保留递增时间戳检查。
    bool synchronize(int64_t epochNs, uint64_t localUs) {
        if (epochNs <= 0 || localUs > uint64_t(INT64_MAX / 1000)) return false;
        offsetNs_ = epochNs - static_cast<int64_t>(localUs) * 1000;
        syncUs_ = localUs;
        clockReady_ = true;
        return true;
    }

    int64_t toRosTimeNs(uint64_t sampledUs, uint64_t nowUs) const {
        if (!clockReady_ || sampledUs == 0 || sampledUs > nowUs || nowUs < syncUs_ ||
            nowUs - syncUs_ > uint64_t(Config::timeSyncMaxAgeMs) * 1000 ||
            sampledUs > uint64_t(INT64_MAX / 1000)) return 0;
        const int64_t localNs = static_cast<int64_t>(sampledUs) * 1000;
        if (offsetNs_ > 0 && localNs > INT64_MAX - offsetNs_) return 0;
        const int64_t stampNs = offsetNs_ + localNs;
        return stampNs > 0 && stampNs / 1000000000 <= INT32_MAX ? stampNs : 0;
    }

    bool update(const WheelControl::Status& sample, uint64_t nowUs) {
        const uint64_t sampledUs = sample.odomTimestampUs;
        constexpr auto maxSampleAgeUs = uint64_t(Config::controlPeriodMs) *
            (Config::odomHeadingMode == Config::HeadingMode::Fused ? 3000 : 2000);
        if (!sample.odomUpdated || sampledUs <= lastSampleUs_ || sampledUs > nowUs ||
            nowUs - sampledUs > maxSampleAgeUs) return false;
        const int64_t stampNs = toRosTimeNs(sampledUs, nowUs);
        if (stampNs <= lastStampNs_) return false;
        const auto& pose = sample.odometry.pose;
        const auto& velocity = sample.odometry.bodyVelocity;
        if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw) ||
            !std::isfinite(velocity.linear) || !std::isfinite(velocity.angular)) return false;

        // 使用采样时间，而不是发送时间，避免 Wi-Fi 延迟被误认为运动发生时间。
        value.header.stamp.sec = static_cast<int32_t>(stampNs / 1000000000);
        value.header.stamp.nanosec = static_cast<uint32_t>(stampNs % 1000000000);
        value.pose.pose.position.x = pose.x;
        value.pose.pose.position.y = pose.y;
        value.pose.pose.orientation.z = std::sin(pose.yaw * 0.5);
        value.pose.pose.orientation.w = std::cos(pose.yaw * 0.5);
        // Odometry.twist 属于 child_frame_id，不能使用旋转到 odom 下的 vx/vy。
        value.twist.twist.linear.x = velocity.linear;
        auto yawRate = velocity.angular;
        if (Config::odomHeadingMode == Config::HeadingMode::Fused && lastSampleUs_ != 0 &&
            sampledUs - lastSampleUs_ <= Odom::maxFusionIntervalUs) {
            constexpr double tau = 6.28318530717958647692;
            yawRate = std::remainder(pose.yaw - lastYaw_, tau) / ((sampledUs - lastSampleUs_) * 1e-6);
        }
        value.twist.twist.angular.z = yawRate;
        lastYaw_ = pose.yaw;
        lastSampleUs_ = sampledUs;
        lastStampNs_ = stampNs;
        return true;
    }

private:
    char odomFrame_[5] = "odom";
    char baseFrame_[15] = "base_footprint";
    bool clockReady_ = false;
    double lastYaw_ = 0;
    int64_t offsetNs_ = 0, lastStampNs_ = 0;
    uint64_t syncUs_ = 0, lastSampleUs_ = 0;
};
} // namespace RosOdometry
