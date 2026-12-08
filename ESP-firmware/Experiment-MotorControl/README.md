# Experiment-MotorControl 轮速控制实验

ESP32-WROOM-32E 的独立轮速实验，提供双轮 PI、编码器测速和速度斜坡。默认环境通过 USB 调试，上电保持禁用。实车 ROS 2 控制使用 [MainProject](../MainProject/README.md)。

## 实验固件参数

| 项目 | 值 |
| --- | --- |
| 左/右Kp、Ki、Kd | 400、900、0 |
| 控制周期 | 20 ms（50 Hz），使用实际dt |
| 速度参考变化率 | 0.3 m/s² |
| 普通输出上限 | ±95% |
| 速度单位与范围 | 轮缘线速度m/s，各轮±0.45 |
| 建议常规目标 | 本次条件下先不超过0.35 m/s |
| 测速低通时间常数 | 40 ms |
| 命令租期 | 1秒，超时禁用、清零 |

SPEED零速命令经过斜坡减速；STOP/故障停机直接撤驱动，不等待斜坡。实际停止距离取决于车体滑行。默认参数保存在`include/RobotConfig.hpp`，运行时修改不写入非易失存储，复位恢复编译默认。

## 文档与数据入口

- [控制接口](docs/CONTROL_API.md)：C++ API、串口命令、遥测及恢复调试Wi-Fi。
- [算法说明](docs/CONTROL_ALGORITHM.md)：测速、滤波、PI抗饱和、参考斜坡、启停及验证边界。
- [运动学与里程计](docs/KINEMATICS_ODOM.md)：正逆运动学、初始姿态 odom 坐标、C++/串口读取及实机验收。
- [2026-11-15归档](../../data/motor_control/2026-11-15/README.md)：原始数据副本、曲线、SHA-256清单及逐阶段统计。
- [启动前后对比](../../data/motor_control/2026-11-15/figures/startup_ramp_comparison.png)、[高速验证](../../data/motor_control/2026-11-15/figures/ground_high_speed_summary.png)。
- [台架调参](TUNING_LOG.md)、[地面试验](GROUND_RESULTS.md)和[速度斜坡整定](RAMP_TUNING.md)记录了各阶段参数和结果。

## 速度控制接口

```cpp
#include <WheelControl.hpp>
// 当前main.cpp已在setup()调用WheelControl::begin()。
WheelControl::setTargetSpeeds(left_mps, right_mps); // 设置，不自动启动
WheelControl::enable();                          // 显式启用
// 后续周期设置速度，或调用heartbeat()保持1秒命令租期。
WheelControl::setTargetSpeeds(0.0f, 0.0f);         // 正常平滑减速
WheelControl::stop();                            // 禁用，绕过斜坡
```

以上是集成示例，固件不会在开机时自动执行运动。完整语义和线程限制见[接口文档](docs/CONTROL_API.md)。

机体速度可用 `WheelControl::setBodyVelocity(v,w)` 设置；通过 `WheelControl::getOdometry(sample)` 或串口 `ODOM` 读取初始姿态建立的 odom 坐标 `(x,y,yaw)`。与 PID 共用 50 Hz 采样任务，停车或手推时仍更新，详见[运动学与里程计](docs/KINEMATICS_ODOM.md)。

USB串口115200、每行一个命令：

```text
STATUS
SPEED 0.10 0.10
ENABLE
PING
SPEED 0 0
STOP
```

SPEED/ENABLE/PING刷新租期；上例ENABLE后会请求运动，须持续心跳或更新速度。STATUS不会刷新租期。交互工具可自动发送心跳并保存CSV：

```bash
~/.platformio/penv/bin/python tools/pid_client.py --serial /dev/ttyUSB0 shell
```

工具启动先停车，不自动启用；退出发送STOP。VOFA+仍可接收Python在**电脑本机**转发的UDP1348、JustFloat，Δt=20 ms；此过程不需要小车开启Wi-Fi。通道0/1外部命令、2/3实际轮速、14/15内部参考。

## 构建与烧录

从仓库根目录执行，烧录时使用实际串口。

```bash
cd ESP-firmware/Experiment-MotorControl
~/.platformio/penv/bin/pio run -e fishbot
~/.platformio/penv/bin/pio run -e fishbot -t upload --upload-port /dev/ttyUSB0
```

默认环境为`fishbot`，`include/DebugConfig.hpp`中的`EXPERIMENT_ENABLE_DEBUG_WIFI=0`，不启动AP/STA、不收发小车UDP。`WifiSecrets.hpp`继续保留在本地并被git忽略，普通版本不包含该配置。

调试Wi-Fi代码及配置没有删除。若 `include/WifiSecrets.hpp` 已配置手机热点，Wi-Fi调试固件只加入该热点，电脑可保持联网；小车AP只在未配置热点时启用。需要时显式选择：

```bash
~/.platformio/penv/bin/pio run -e fishbot_wifi_debug
# 只有显式烧录这个环境才恢复小车Wi-Fi调试。
~/.platformio/penv/bin/pio run -e fishbot_wifi_debug -t upload --upload-port /dev/ttyUSB0
```

平台固定为本机验证的espressif32 8.0.0 / Arduino-ESP32 3.3.12。保留原MCPWM库，它使用旧ESP-IDF驱动，编译有弃用提示。

## 目录

```text
include/RobotConfig.hpp     硬件与控制默认参数
include/DebugConfig.hpp     默认关闭的调试Wi-Fi开关
lib/WheelControl/          公共速度控制API、控制任务、PCNT/MCPWM
lib/PidController/         PID数学实现
lib/SpeedRamp/             参考斜坡数学实现
lib/Kinematics/            差速正逆运动学、坐标速度转换
lib/Odom/                  使用编码器采样的 odom 位姿积分
src/main.cpp              USB/可选Wi-Fi适配与遥测
trials/                   历史试验和参数配置JSON
docs/                    接口和算法文档
tools/                   记录、试验执行和分析工具
test/native/             本机运行的 C++ 与 Python 回归测试
```

新采集默认写入根目录下的 `data/local/motor_control/captures/`。

历史ground_01～10是在无斜坡固件上执行；在当前固件重现实验须明确选择`RAMP 0`。ground_11/12为带斜坡验证。普通Wi-Fi关闭版本应使用USB工具；如需执行无线历史试验，先显式恢复Wi-Fi调试固件。

## 回归验证

以下命令从本实验目录执行。

```bash
g++ -std=c++11 -Wall -Wextra -Werror -I lib/PidController lib/PidController/PidController.cpp test/native/pid_test.cpp -o /tmp/fishbot_pid_test
/tmp/fishbot_pid_test
g++ -std=c++11 -Wall -Wextra -Werror -I lib/SpeedRamp test/native/ramp_test.cpp -o /tmp/fishbot_ramp_test
/tmp/fishbot_ramp_test
~/.platformio/penv/bin/python -m unittest discover -s test/native -p 'test_*.py'
```

发布整理与板端验证结果见[RELEASE_CHECK.md](docs/RELEASE_CHECK.md)。
