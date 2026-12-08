#pragma once
#include <cstdint>
#include "Odom.hpp"

// 左轮=0，右轮=1；轮速为轮缘线速度 m/s，正值表示车体前进。
// 接口可从普通任务调用，不可从中断调用。
namespace WheelControl {
enum class Fault : uint8_t { None, CommandTimeout, ControlTiming, Encoder };
struct Status {
    bool enabled = false;
    Fault fault = Fault::None;
    float target[2] = {};    // 逆运动学的目标轮速
    float reference[2] = {}; // 斜坡处理后送给 PI 的轮速
    float measured[2] = {};  // 编码器低通滤波轮速
    int duty[2] = {};        // 实际输出，-95..95 %（车体前进极性）
    Odom::State odometry;    // 从本次上电原点积分，停车/手推时仍更新
    uint64_t odomTimestampUs = 0;
    bool odomUpdated = false;
    int64_t ticks[2] = {};  // Signed cumulative counts in vehicle-forward polarity.
    uint64_t tickTimestampUs = 0;
};
void begin(); // 初始化 PCNT/MCPWM，启动独立 50 Hz 控制任务；上电不运动。
// v: 机体 +x (m/s)，w: 绕 +z 逆时针 (rad/s)。一次原子更新两轮并使能。
// 任一轮超过 ±maxTargetSpeed 或输入非有限值：停车并返回 false。
// v=w=0：直接撤驱动；每条有效非零命令刷新 5 秒超时，通信心跳不刷新。
bool setBodyVelocity(double v, double w);
void stop(); // 下个控制周期撤驱动，绕过斜坡；不施加主动制动。
Status getStatus();
} // namespace WheelControl
