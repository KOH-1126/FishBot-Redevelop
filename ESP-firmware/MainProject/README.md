# MainProject 主控固件

FishBot 的 ESP32 主控固件。通过 micro-ROS Wi-Fi 接收 `/cmd_vel`，执行双轮 PI 控制，并发布融合编码器与陀螺仪航向的 `/odom`。USB 用于烧录和串口日志。

```text
/cmd_vel → micro-ROS Agent → ESP32 → 差速逆运动学 → 速度斜坡 → PI / MCPWM
                                                     ↑ 编码器反馈
/odom    ← micro-ROS Agent ← ESP32 ← 编码器与陀螺仪
```

## 构建与烧录

从仓库根目录进入 `ESP-firmware/MainProject`。首次配置可复制 [Wi-Fi 模板](include/WifiSecrets.example.hpp)为 `include/WifiSecrets.hpp`，填好网络参数再构建。将示例的 USB 设备换成实际串口。

```bash
cd ESP-firmware/MainProject
~/.platformio/penv/bin/pio run -e fishbot
~/.platformio/penv/bin/pio run -e fishbot -t upload --upload-port /dev/ttyUSB0
```

`include/WifiSecrets.hpp` 填同一 2.4 GHz 网络的 SSID/密码、备用电脑 IPv4 和 Agent UDP 端口（默认 8888），已被 Git 忽略。主控默认自动发现 Agent：在同一热点、发现报文能够通过时，电脑 IP 或 Agent 端口变化后无需重新烧录。ROS Domain ID 两端默认均为 0。

主控 Wi-Fi 主机名为 `fishbot-main-board`，在 `include/RobotConfig.hpp` 的 `wifiHostname` 配置，
连接热点前设置并通过 DHCP 告知热点。烧录后重启并重新连接生效；热点若缓存旧设备名，需刷新设备列表或清除旧记录。

### 自动发现 Agent

`../../scripts/run_agent.sh` 默认同时运行 Agent 和 UDP `8890` 发现服务；
`../../scripts/start_host.sh` 通过相同入口自动启用，无需增加终端或启动项。
主控未连接 Agent 时每 2 秒广播查询，电脑单播回复，主控使用回复的源 IP 和其中的 Agent 端口建立 micro-ROS 会话。
已连接时不接受发现回复来切换目标；连接丢失后先停车、关闭旧会话，再重新发现。

发现服务只在其 Agent 进程存活期间运行，并随 Agent 一起退出。
主控每次 Wi-Fi 重连或 Agent 会话丢失后重新发现，不将学习到的电脑地址写入 Flash。
`RobotConfig.hpp` 的 `agentAutoDiscovery` 可禁用板端发现，`agentDiscoveryPort` 默认 `8890`。
电脑端可通过 `AGENT_DISCOVERY=0 ../../scripts/run_agent.sh` 只启动原始 Agent。

主控等待发现回复 1 秒后，也会尝试 `MICRO_ROS_AGENT_IP` / `MICRO_ROS_AGENT_PORT` 中的备用地址，
同时继续发现。热点屏蔽广播、UDP 8890 不通或使用原始 Agent 时，备用地址需与实际电脑地址一致。
更换 Wi-Fi 名称/密码仍需修改配置并烧录。发现回复校验版本、ROS domain、随机查询编号、源网段和端口；
同一热点有多台上位机提供发现服务时，主控可能连接其中任一台，连接建立后保持该目标。

协议 v1：网络字节序；请求 10 字节为 `FBRQ`、版本 uint8、domain uint8、随机编号 uint32；
回复 12 字节为 `FBRA`、相同版本/domain/编号、Agent 端口 uint16。与雷达 UDP 8889 和 micro-ROS 数据流分开。

固定平台为 Espressif32 8.0.0 / Arduino-ESP32 3.3.12，保留电机实验的 IDF 5 PCNT 实现。micro-ROS 使用 Humble，并固定依赖提交；`../../scripts/microros_flags.py`（位于 MyProject 根目录的 `scripts/`）处理新版平台嵌套编译参数及 micro-ROS CMake 所需的 `sdkconfig.h` 路径。

修改 `microros.meta` 后需先执行 `pio run -e fishbot -t clean_libmicroros`，再重新构建，才能更新已缓存的 micro-ROS 静态库。

## 上位机联调

整车联调从仓库根目录运行 `./scripts/start_host.sh`。上位机构建步骤见根目录 `README.md` 的「构建与启动」一节。只检查主控时，可在不同终端单独运行 Agent 和键盘。

先启动 Agent。脚本优先使用 MyProject 根目录 `.agent_ws`，没有时依次复用旧的 `ESP-firmware/MainProject/.agent_ws`、`ESP-firmware/Experiment-microros/.agent_ws`；均没有时先执行 `../../scripts/build_agent.sh`。也可用 `AGENT_WS=/绝对路径` 指定已有安装。

```bash
cd ESP-firmware/MainProject
../../scripts/run_agent.sh
```

同一 UDP 端口只运行一个 Agent，启动后保持该终端打开，键盘和话题检查放在其他终端。如果提示端口已占用，脚本会显示占用进程；已有 Agent 可直接使用，需要重启时先在原终端按 `Ctrl-C`。脚本不会自动终止已有进程。

另开一个终端运行键盘节点，依赖 `ros-humble-teleop-twist-keyboard`。默认速度设为 0.15 m/s、角速度 0.8 rad/s，低于常见的 0.5 m/s 默认值，避免超出轮速范围。

```bash
cd ESP-firmware/MainProject
../../scripts/run_keyboard.sh
```

- 按一次 `i` / `,`：前进 / 后退，松开后继续执行，最多保持 5 秒。
- 按一次 `j` / `l`：原地左转 / 右转，同样保持最后指令。
- `u` / `o` / `m` / `.`：前进或后退转弯。
- `k` / `K` 或空格：立即发送零速度停车，不等待 5 秒；`Ctrl-C`：退出并发送零速度。
- `q/z` 调整线速度和角速度；`w/x` 调整线速度；`e/c` 调整角速度。

上电和键盘节点启动时小车保持静止；按下运动键才请求运动。本机 Humble 键盘节点只在按键事件到来时发布，不做定时重发；车端执行最后一条有效指令，松开按键不立即停车。连续 5 秒没有新指令才超时停车，再次按下运动键会重新开始 5 秒计时；需要更长时间运动时，在超时前再次按键即可。不要使用大写键的侧移模式。可以通过 `../../scripts/run_keyboard.sh -p speed:=0.10 -p turn:=0.5` 覆盖速度。

终端 3 可检查话题；所有终端使用相同 domain：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
ros2 node info /fishbot
ros2 topic info /cmd_vel -v
ros2 topic echo /cmd_vel
```

不用键盘时，可通过以下命令请求低速圆弧运动；第一次实机验收先架空车轮确认方向。

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.10}, angular: {z: 0.50}}'
# Ctrl-C 停止发布后，车端在 5 秒超时后撤驱动。
# 立即发送零速度（新 CLI 发布者等待发现订阅者后发送）：
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

## 速度接口

`/cmd_vel` 使用 `geometry_msgs/msg/Twist`，表达机体坐标系中的运动。`linear.x` 为前进线速度 m/s，`angular.z` 为逆时针角速度 rad/s，其余四个分量忽略。底盘不能侧移。

标定后的有效轮距 `L=0.16367 m`，沿用 `Kinematics::DifferentialDrive::inverse()`：

```text
v_left  = linear.x - angular.z * L / 2
v_right = linear.x + angular.z * L / 2
```

控制器目标是轮缘线速度 m/s。需要轮角速度时使用 `ω=v/r`，`r=0.0325 m`。例如机体 `v=0.10 m/s, w=0.50 rad/s`，两轮目标约为 `0.0591 / 0.1409 m/s`。

| 参数/行为 | 当前值 |
| --- | --- |
| 左、右轮 Kp / Ki / Kd | 400 / 900 / 0 |
| 控制周期 | 独立 FreeRTOS 任务，20 ms（50 Hz），使用实际 dt |
| 目标范围 | 每轮 ±0.45 m/s；任一轮超限则整条拒绝并停车 |
| 输出限制 / 测速滤波 | ±95% / 40 ms 一阶低通 |
| 速度斜坡 | 0.3 m/s²，普通速度变化采用斜坡 |
| 零速度 | `linear.x=angular.z=0` 直接撤驱动，绕过斜坡 |
| 无效命令 | 使用的两个分量为 NaN/Inf 或解算超限时停车 |
| 命令超时 | 5 秒没有新有效速度命令则停车；Agent ping 不续期 |
| 通信异常 | 检测到 Wi-Fi 丢失、会话丢失、executor 异常时停车并重连 |
| 控制异常 | dt >60 ms 或编码器读取失败时停车 |
| 恢复 | 上电/重连本身不会启动；收到新的有效非零命令才恢复运动 |
| 订阅 QoS | Best effort、volatile、keep last 1；兼容可靠/尽力发布者 |

“停车”指下个控制周期撤去 PWM，正常调度下最多约 20 ms；没有主动制动，车体可能滑行。Agent 丢失需连续三次 ping 失败才重建会话；期间由独立任务的 5 秒命令超时负责停车。两轮独立斜坡可能使加减速阶段的曲率偏离目标曲率。

## ROS 里程计与时间同步

小车节点 `/fishbot` 发布 `/odom`，类型为带 `header.stamp` 的 **`nav_msgs/msg/Odometry`**。`header.frame_id="odom"`、`child_frame_id="base_footprint"`；位姿是 odom 下的 `(x,y,yaw)`，yaw 转为单位四元数；速度是 base_footprint 下的 `linear.x` 与 `angular.z`，不是 odom 下的 vx/vy。

航向 `yaw` 从上电初始方向开始。修改 `include/RobotConfig.hpp` 中的 `FISHBOT_ODOM_HEADING_MODE` 后重新编译和烧录即可切换来源。

- `0` 使用纯轮式里程计。机体角速度 `angular.z` 是两轮原始编码器轮速之差除以标定轮距，主控按编码器采样间隔积分得到 `yaw`。
- `1` 使用 IMU。主控按实际采样间隔梯形积分去零偏的 Z 轴角速度，`angular.z` 来自最新 IMU 样本。IMU 中断超过 50 ms 时跳过该段航向积分，里程计暂停直到收到新样本。
- `2`（默认）在主控用 `(1−α) ω_encoder + α ω_imu` 融合航向角速度，并按采样间隔积分得到 `yaw`。墙角实验得到 `α_min = α_max = 0.912708`，所以当前 IMU 权重为 91.27%。公式仍在 `RobotConfig.hpp` 接受 `α_min`、`α_max` 和 `ω₀`。主控用本地时间在每个编码器采样区间内计算陀螺仪的平均角速度，区间结束后留一个控制周期取得两端的 IMU 样本。缺少配对样本或出现超过 55 ms 的 IMU 缺口时，该区间使用编码器。发布的 `twist.angular.z` 通常为相邻里程计消息之间的平均融合角速度。

各模式的前进速度 `linear.x` 都取两轮原始编码器轮速的平均值，并沿对应航向积分得到 `x/y`。

发布目标频率 **20 Hz（50 ms）**，低于编码器/里程计积分的 **50 Hz（20 ms）**。每次取最新有效采样，停车和手推时照常发布；不重复发送同一采样，不发送读取失败或过旧的采样。Wi-Fi/Agent 等待在 Arduino loop 任务中执行，50 Hz 电机任务保持独立。发布使用 reliable/volatile QoS，支持 Nav2 的默认可靠订阅，也支持 best-effort 订阅。`microros.meta` 将包上限设为 1024 字节，让带协方差的里程计可在一个包中发送，减少分片；可靠发送等待 ACK 最多 50 ms，Agent 探测和时间同步则允许 250 ms 的热点抖动。

连接 Agent 后通过 `rmw_uros_sync_session()` 与电脑校时，成功后每 **30 秒**重新同步。用 Agent 的 Unix 时间和 `esp_timer_get_time()` 建立映射，将**编码器采样时刻**换算为 `stamp.sec/nanosec`，避免把网络发送延迟加进里程计时间。首次同步失败则每秒重试，成功前暂停发布 `/odom`；短时校时失败沿用上次参考，超过 **120 秒**未成功校时则暂停发布。重连后必须重新校时；校时导致时间倒退时跳过相应采样，避免发出递减时间戳。时间同步不会改变积分采用的实际 dt，也不会刷新运动指令的 5 秒租期。

电脑端使用系统时间，即 `use_sim_time=false`。如果其他传感器在另一台电脑上，该电脑也需要与 Agent 主机同步系统时间。时间同步解决时间基准对齐，不代表 Wi-Fi 链路达到硬实时精度。

协方差暂用 `RobotConfig.hpp` 中的可调对角线初值，**尚未实测标定**；未观测的 z/roll/pitch 设置较大方差。后续可按实际误差调整。

固件发布里程计消息，**不广播 TF**。上位机独立包 `fishbot_odometry` 订阅 `/odom` 并广播 `odom → base_footprint`：在工作空间构建后运行 `ros2 launch fishbot_odometry odom_tf.launch.py`。 [上位机里程计 TF](../../ros2_packages/fishbot_odometry/README.md)导航参数中的 `robot_base_frame` 应与 `base_footprint` 一致。后续使用 `robot_localization` 广播同一 TF 时应停止此转发节点，确保唯一来源；传感器等其他坐标变换也需完整配置。

Agent 运行后，可从仓库根目录检查里程计。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
ros2 topic echo /odom --once
ros2 topic hz /odom
# 只读检查 35 秒，跨过一次周期校时；不会发布 cmd_vel。
python3 scripts/check_odometry.py
```

## 板内 IMU 采样

主工程包含 LSM6DS3TR-C 驱动及 33 Hz 低通、±250°/s 量程和 100 Hz 采样目标，标定固件复用这组设置。在板端按芯片坐标系减去静态零偏 `(0.024536, -0.049466, -0.012247)` rad/s，比例系数均为 `1.0`。[IMU 配置](lib/FishBotGyro/src/ImuConfig.hpp) · [标定系数](include/ImuCalibration.hpp) · [零偏归档](../../data/README.md#imu-静置零偏)

默认模式 2 使用本地 IMU Z 轴角速度计算航向，Wi-Fi 通过 `/odom` 提供估计结果。IMU 标定流程由独立的 [ImuCalibration 固件](../ImuCalibration/README.md) 提供。

## 代码与验证

```text
src/main.cpp                  启动控制任务并轮询 ROS
src/MicroRos.cpp              Wi-Fi 重连、ROS 生命周期、Twist 回调
include/RobotConfig.hpp       引脚、尺寸、控制参数
lib/WheelControl/             双轮闭环任务、命令超时、状态快照
lib/Kinematics/               原差速正逆运动学
lib/Odom/                     编码器里程计与航向积分
lib/FishBotGyro/               陀螺仪驱动与采样配置
lib/RosOdometry/              Odometry 消息封装、采样时间映射与有效性检查
lib/PidController/            抗积分饱和 PI/PID
lib/SpeedRamp/                速度参考斜坡
../../scripts/                MyProject 根目录的 Agent、键盘、编译兼容与测试入口
```

`WheelControl::getStatus()` 返回目标/参考/实测轮速、PWM、故障与里程计快照。有效的编码器前进速度和 IMU 航向在停车和手推时也用于更新里程计。`odomUpdated` 和 `odomTimestampUs` 表示有效性和采样时间。ROS 层将该快照发布为 `/odom`。故障枚举：`None`、`CommandTimeout`、`ControlTiming`、`Encoder`。

```bash
~/.platformio/penv/bin/pio run -e fishbot
../../scripts/test_native.sh
```

原生测试覆盖 PI 抗饱和/方向/收敛、斜坡、正逆运动学与里程计，以及真实 `WheelControl.cpp` 配合模拟 PCNT/PWM/时钟的控制链路：直行、倒车、转向、重复命令不重置斜坡、零速/无效值/超限停车、5 秒保持/续期/超时、时钟回绕、控制周期异常、编码器失败与恢复、手推积分。模拟不验证接线、无线质量和真实执行器响应；板端烧录及 Wi-Fi 键盘实车验收需另行执行。

`ros_odometry` 测试使用实际生成的 ROS C 消息头，覆盖 frame、四元数、机体系速度、协方差、采样时间而非发送时间、未同步/陈旧/重复/未来采样拒绝、重新校时、时间倒退和同步参考过期。首次运行前需先构建一次，生成 `.pio` 中的消息头。

主控早期整合、USB 烧录、静止里程计和 Agent 重连的验收过程见 [实机验证记录](VALIDATION.md)。航向权重对应的试次、离线报告和独立确认图见[航向融合归档](../../data/README.md#航向融合)。

参考：[micro_ros_platformio](https://github.com/micro-ROS/micro_ros_platformio)、[Espressif PCNT](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32/api-reference/peripherals/pcnt.html)、[Nav2 里程计要求](https://github.com/ros-navigation/docs.nav2.org/blob/rolling/docs/configuration_and_development/first_time_robot_setup_guide/odom/setup_odom.md)、[micro-ROS 校时 API](https://github.com/micro-ROS/rmw_microxrcedds/blob/humble/rmw_microxrcedds_c/include/rmw_microros/time_sync.h)。
