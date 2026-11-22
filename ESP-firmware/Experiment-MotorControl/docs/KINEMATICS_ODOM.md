# 正逆运动学与 odom

实现位于 `lib/Kinematics/`、`lib/Odom/`，与现有轮速 PID 共用 `WheelControl` 的 20 ms（50 Hz）FreeRTOS 任务。没有 ROS 2 依赖。

## 坐标和单位

- 控制任务初始化编码器基准时建立 odom：两轮中点为原点，初始车头为 +x、左侧为 +y，初始姿态 `(0,0,0)`。当前把它作为惯性坐标系。
- 位置 m、时间 s、角度 rad；逆时针航向角/角速度为正，两轮前进速度为正。
- 轮子直径 65 mm，公式中的半径 `r=0.0325 m`；半轮距 `l=0.087 m`，完整轮距 `b=0.174 m`。默认值在 `include/RobotConfig.hpp`。
- API 按 **left、right** 排列；笔记下标 1 是 right，下标 2 是 left。
- 保留原有 `metersPerTick[]` 和方向标定。轮径只用于角速度和轮缘线速度换算；编码器位移直接用 m/tick 换算，不能重复乘半径。

## 求解与采样

当前 PID 使用轮缘线速度 `vL`、`vR`，公式等价写为：

```text
正运动学：v = (vL+vR)/2，w = (vR-vL)/b
odom速度：vx = v*cos(yaw)，vy = v*sin(yaw)
逆运动学：vL = v-b*w/2，vR = v+b*w/2
轮角速度：phi_dot_L = vL/r，phi_dot_R = vR/r
```

`Kinematics::DifferentialDrive` 提供 `forward()`、`inverse()`、`toOdom()`、`angularToLinear()`、`linearToAngular()`。纯数学模块无 Arduino/FreeRTOS 依赖；无效几何和非有限数值返回 false，不修改输出。

每周期共用一组左右编码器读数与实际时间戳。odom 使用**未经低通滤波的实测轮速**；低通轮速继续供 PID 反馈。正常采样时，两者使用同一个实测 Δt，20 ms 是期望节拍，不是固定积分时间。odom 不使用目标速度、参考速度或 PWM 估计位移。

按笔记使用前向欧拉积分（“线性插值”实际是在离散时间上积分速度）：

```text
x[k+1]   = x[k]   + v[k]*cos(yaw[k])*dt
y[k+1]   = y[k]   + v[k]*sin(yaw[k])*dt
yaw[k+1] = yaw[k] + w[k]*dt
```

位姿用 double 累加，航向角归一化至 `[-pi,pi)`。位置增量使用上一时刻航向角；输出 `odomVelocity` 则是在更新后的当前航向角上转换的速度。

未使能、停车、超时后仍更新 odom，包含滑行和手推位移。STOP/ENABLE 不重置坐标；固件重启建立新原点。串口和网络发送留在 `loop()`，控制任务只发布快照。

任一编码器读取失败时不更新 odom，保留有效位姿、时间戳和两侧计数基准，`updated=false`，控制器按原规则锁存故障 3 并停车。下一组双侧读取成功时，从上一组有效计数与时间计算整个间隔的累计位移和平均速度，避免假归零造成位置跳变；不能重建缺失期间的具体转弯轨迹。

控制间隔超过 60 ms 时仍故障停车；如果编码器可读，odom 继续使用实际间隔记录测得的运动，不截断成 20 ms。前向欧拉在长间隔或快速转弯时误差更大。

## C++ 与串口接口

```cpp
#include <WheelControl.hpp>
// setup() 已调用 begin()。从普通任务读取，不在 ISR 调用。
WheelControl::Odometry sample;
if (WheelControl::getOdometry(sample)) {
    const double x = sample.state.pose.x;       // odom x，m
    const double y = sample.state.pose.y;       // odom y，m
    const double yaw = sample.state.pose.yaw;   // rad
    // state.bodyVelocity：机体 v、w；state.odomVelocity：odom 下 vx、vy、w。
    // updated：最近控制周期是否成功更新；timestampUs/sequence：最后有效采样。
}
// 需要运动时设置机体速度；只设置目标，不自动使能。
const bool accepted = WheelControl::setBodyVelocity(0.10f, 0.50f);
// 此例 left=0.0565 m/s，right=0.1435 m/s。
// accepted 后按需显式 enable()，并持续刷新命令或心跳。
```

第一组有效 odom 采样之前 `getOdometry()` 返回 false；之后用 `updated`、时间戳、序号判断新鲜程度。`getStatus()` / `getTelemetry()` 也携带同一控制帧的 odometry。现有 17 通道遥测格式保持兼容。

115200 串口新增命令：

| 命令 | 行为 |
| --- | --- |
| `ODOM` | 查询 odom 坐标及速度；不刷新命令租期，不使能 |
| `TWIST 0.10 0.50` | 机体 v=0.10 m/s、w=0.50 rad/s，经逆运动学设置轮速并刷新租期；不使能 |

`ODOM` 回执为 `OK ODOM ready=... updated=... x=... y=... yaw=... vx=... vy=... v=... w=... dt_ms=... time_us=... seq=...`。`x/y` 为 odom 坐标，`yaw` 为 rad，`vx/vy` 为 odom 速度，`v/w` 为机体速度。`time_us` 是设备启动后最后有效采样的微秒时间；读取失败时保留旧时间和数据。

`TWIST` 任一轮超出 ±0.45 m/s 时整条拒绝，不分别截断，不改变现有命令或刷新租期。原有每轮斜坡、限幅、超时继续生效。两轮独立斜坡期间的瞬态曲率不保证等于目标曲率。

## 验证与明日实机测试

```bash
cd /home/jiaqingyang/ros2_ws/MyProject/ESP-firmware/Experiment-MotorControl
g++ -std=c++11 -Wall -Wextra -Werror -I lib/Kinematics -I lib/Odom lib/Kinematics/Kinematics.cpp lib/Odom/Odom.cpp test/native/kinematics_odom_test.cpp -o /tmp/fishbot_kinematics_odom_test
/tmp/fishbot_kinematics_odom_test
~/.platformio/penv/bin/pio run -e fishbot -e fishbot_wifi_debug
```

数学测试覆盖正逆解、轮角速度转换、直行/倒车、原地转向、转向后沿 odom +y 行驶、圆弧、时间抖动、角度归一化及无效数值。

2026-11-17 未连接小车，仅做本机测试和编译；按计划 2026-11-18 再做实机验证。已移除 `loop()` 内循环自动调用运动验收的行为，保留 `testMove()` 供手动使用，上电不会自动运动。

明天建议先不使能电机，用手推验证：

1. 烧录后发送 `ODOM`，确认 `ready=1 updated=1`；静置时 x/y/yaw 近似零且不持续漂移。
2. 沿初始车头推已知距离（如 0.5 m）；预期 x 增加，y/yaw 接近零。倒推回来应减小 x。
3. 围绕两轮中点逆时针转约 90°；预期位置基本不变，yaw 约 `1.5708`。沿新车头推 0.5 m，预期主要增加 odom 的 y。
4. 方向验证后，用 `TWIST`、`ENABLE` 和持续心跳低速验收直行/转弯。原有 Python shell 会自动发送心跳；`ODOM` 本身不维持运动租期。

纯轮式里程计会累积轮径、轮距和打滑误差，软件测试不能代替实机标定。本次未接入 ROS 2、TF、地图或外部定位修正。
