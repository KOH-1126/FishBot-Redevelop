# 轮速控制接口

## C++接口（后续接上位机或ROS 2回调）

头文件：`lib/WheelControl/WheelControl.hpp`。所有速度为**轮缘线速度m/s**，正值为车前进；0左轮、1右轮，沿用FishBot笔记与用户确认的引脚及方向。

```cpp
#include <WheelControl.hpp>

// setup()中只调用一次；当前main.cpp已调用，不要再重复创建控制任务。
WheelControl::begin();

// 显式设置速度和启用。以下仅演示API，默认固件不会自行执行这段运动。
if (WheelControl::setTargetSpeeds(0.10f, 0.10f)) {
    WheelControl::enable();
}

// 后续命令可由串口解析器、上位机通信回调等任务定期调用。
WheelControl::setTargetSpeeds(left_mps, right_mps);
// 如果速度保持不变，也要周期刷新命令或发送心跳。
WheelControl::heartbeat();
// 普通平滑减速：仍需保持通信心跳，待参考降为0。
WheelControl::setTargetSpeeds(0.0f, 0.0f);
// 立即撤驱动：绕过斜坡，下一控制周期禁用并清零。
WheelControl::stop();
auto status = WheelControl::getStatus();
```

这些接口可从普通FreeRTOS任务调用，不可直接在ISR内调用。控制任务独占硬件和PI状态，接口通过短临界区交换命令与快照。若以后从中断收数据，先通知任务，再由任务调用控制接口。

| API | 语义 |
| --- | --- |
| `begin()` | 初始化MCPWM/PCNT并启动50 Hz任务；初始化错误触发ESP_ERROR_CHECK/configASSERT，初始化输出为0 |
| `setTargetSpeeds(left,right)` | 原子设置两轮命令并刷新1秒租期；均须有限且各在±0.45 m/s内，否则整对拒绝；不会自动启用 |
| `setBodyVelocity(v,w)` | 机体线速度m/s、逆时针角速度rad/s，经逆运动学设置左右轮；任一轮超限整对拒绝；不会自动启用 |
| `enable()` | 显式启用、清故障并刷新租期；重复调用保持运行中的积分与参考，不反复重置 |
| `heartbeat()` | 仅刷新租期，不改变速度或启用状态 |
| `stop()` | 禁用，清外部目标与开环输出；下一控制周期参考和输出置0，不等待斜坡 |
| `getStatus()` | 读取配置、命令、使能、故障及最新遥测快照 |
| `getTelemetry(out)` | 最新快照、不消费；sequence是完整uint32供调用者识别新样本 |
| `getOdometry(out)` | 读取初始姿态建立的odom坐标x/y/yaw及速度；包含最后有效采样时间、序号和updated标志 |
| `setPidGains(Wheel::Both,kp,ki,kd)` | 设置两轮增益并重置PI；也可选Left或Right |
| `setDutyLimit(percent)` | (0,100]，更新输出/积分限幅，重置PI |
| `setRampRate(rate)` | [0,2] m/s²；0为阶跃试验旁路，普通运行0.3 |
| `setOpenLoopDuty(left,right)` | 保留的开环诊断接口；各±100%，仍受限幅、启用和超时保护 |

增益范围为Kp/Ki各[0,10000]、Kd[0,1000]；所有浮点接口拒绝NaN/Inf。正常命令建议10～50 Hz；超过1秒未刷新会禁用并清零，心跳恢复不会自动重新启用。超时后必须重新设置目标并显式启用。

故障码：0正常、1命令超时、2控制间隔异常、3编码器读取失败。`stop()`保留故障码供诊断；`enable()`清除锁存故障，若故障持续会在下一控制周期再次禁用。

## USB串口接口（烧录版本保留）

115200、8N1、每行一个ASCII命令，大小写严格，建议以LF结束。回执`OK ...`或`ERR ...`。默认不主动发送遥测。

| 命令 | 行为 |
| --- | --- |
| `SPEED 0.10 0.10` | 设置左右轮外部目标并刷新租期，不自动启用 |
| `TWIST 0.10 0.50` | 设置机体v=0.10 m/s、w=0.50 rad/s，逆运动学得到轮速；不自动启用 |
| `ODOM` | 返回odom下x/y/yaw和速度、有效性、时间戳；不刷新租期 |
| `ENABLE` | 显式启用 |
| `PING` | 心跳 |
| `SPEED 0 0` | 普通平滑减速，仍需心跳 |
| `STOP` | 绕过斜坡撤驱动 |
| `STATUS` | 配置、状态、最新速度/参考/输出及wifi=off/debug；不刷新租期 |
| `STREAM 1` / `STREAM 0` | 开启/关闭串口FireWater遥测；不刷新租期 |
| `PID B 400 900 0` | 两轮增益；L/R单轮 |
| `LIMIT 95` | 输出限幅 |
| `RAMP 0.3` | 参考变化率上限 |
| `PWM 8 0` | 保留的开环诊断命令，非正常速度接口 |

Python交互控制并自动心跳、记录CSV、转发VOFA+：

```bash
cd /home/jiaqingyang/ros2_ws/MyProject/ESP-firmware/Experiment-MotorControl
~/.platformio/penv/bin/python tools/pid_client.py --serial /dev/ttyUSB0 shell
```

shell启动先STOP，不自行ENABLE；退出STOP并关STREAM。只有一个程序占用串口，VOFA+接收脚本转发的本机UDP1348、JustFloat，Δt=20 ms。USB也可直接用普通串口客户端发命令。

## 遥测

odom的C++接口、字段和独立`ODOM`命令见[运动学与里程计](KINEMATICS_ODOM.md)。以下17通道遥测格式保持兼容，不在末尾追加位姿字段。

USB为`d:ch0,...,ch16\n`文本；脚本转为17个小端float32及`00 00 80 7F`尾（72字节）。调试Wi-Fi也直接发送此JustFloat帧。

| 通道 | 内容 |
| --- | --- |
| 0/1 | 左/右外部速度命令，m/s |
| 2/3 | 左/右滤波反馈，m/s |
| 4/5 | 左/右逻辑PWM，占空比%，已取整 |
| 6/7 | 左/右原始测速，m/s |
| 8 | 实际dt，ms |
| 9 | 使能0/1 |
| 10 | 故障码 |
| 11 | 帧序号，float表示，长时间运行精度有限 |
| 12 | 设备时间，s，float表示 |
| 13 | 输出限幅，% |
| 14/15 | 左/右斜坡后内部参考，m/s |
| 16 | 参考变化率上限，m/s² |

API的uint32 sequence独立于线上的float帧序号，main用它判断新快照，避免float序号长时间运行后重复导致发送停顿。快照发送来不及时丢旧数据，控制任务不等待串口或网络。

## 恢复调试Wi-Fi（配置和代码均保留）

普通构建`fishbot`中`EXPERIMENT_ENABLE_DEBUG_WIFI=0`，不启动AP/STA、不接收UDP命令，私密配置不包含进此版本。

如需恢复，显式构建并烧录调试环境：

```bash
~/.platformio/penv/bin/pio run -e fishbot_wifi_debug
~/.platformio/penv/bin/pio run -e fishbot_wifi_debug -t upload --upload-port /dev/ttyUSB0
```

开关在`include/DebugConfig.hpp`；热点名称和密码保存在本地 `include/WifiSecrets.hpp`（git忽略，不提交）。配置了2.4 GHz手机热点时，调试固件只连接热点，不启动小车AP；未配置热点时才启用默认AP。烧录后串口发送 `STATUS`，待 `STA=` 显示非 `0.0.0.0` 的地址，然后让已连接同一热点的电脑使用 `python tools/pid_client.py --host <STA-IP> shell`。Wi-Fi版沿用UDP 1347命令、SUB订阅及遥测接口。手机热点须允许连接的设备互相通信；手机关闭热点或无线断开时，运动命令在1秒内超时停车。
