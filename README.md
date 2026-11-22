# MyProject · FishBot ROS 2（still under development）

[简体中文](#zh) · [English](#en) · [图片展示 / Gallery](#gallery)

<a name="zh"></a>

## 简体中文

[开发进度](#zh-progress) · [系统架构](#zh-architecture) · [上位机启动](#zh-bringup) · [图片展示](#gallery) · [English](#en)

MyProject 是一个基于 FishBot 双轮差速底盘和 ROS 2 Humble 的实车开发工程，目标是实现二维激光 SLAM（同步定位与建图）和自主导航。工程包含板端 PlatformIO 固件和上位机 ROS 2 功能包，目前已打通底盘控制、轮式里程计、激光扫描和 RViz 可视化链路。

<a name="zh-progress"></a>

### 开发进度

- **底盘控制**：ESP32 通过 micro-ROS 接收 `/cmd_vel`，执行差速运动学解算、编码器反馈的双轮 PI 调速和速度斜坡控制。仓库保留了电机台架与地面调参记录。 [主控固件](ESP-firmware/MainProject/README.md) · [调参记录](ESP-firmware/Experiment-MotorControl/GROUND_RESULTS.md)
- **无线通信与里程计**：主控支持 Agent 自动发现与重连，将编码器积分结果以 `/odom` 发布。上位机按消息时间戳广播 `odom → base_footprint` 动态 TF。仓库记录了实板发现、重连和静止里程计验证。 [实机验证](ESP-firmware/MainProject/VALIDATION.md)
- **二维激光扫描**：ESP8266 从 M1C1 Mini 雷达读取数据，经 Wi-Fi UDP 发送到上位机，驱动组包后发布 `/scan`。实机验收记录约为 10 Hz，每圈 720 个角度格。 [雷达验收](ESP-firmware/Laser_Firmware/VALIDATION.md)
- **机器人模型与联调工具**：完成底盘、车轮及传感器坐标系的 URDF 建模，提供 RViz 配置、键盘遥控和一键启动脚本。 [模型文档](ros2_packages/fishbot_description/README.md) · [启动脚本](scripts/start_host.sh)

**后续工作**：标定雷达安装位姿和运动里程计，接入 SLAM 建图与定位以提供 `map → odom`，再集成 Nav2 并进行实车导航验证。

<a name="zh-architecture"></a>

### 系统架构

| 层级 | 组件 | 职责 |
| --- | --- | --- |
| 板端 | [ESP32 主控](ESP-firmware/MainProject) | 接收速度指令，控制双轮并发布编码器里程计 |
| 板端 | [ESP8266 雷达固件](ESP-firmware/Laser_Firmware) | 读取雷达串口数据，经独立的 UDP 链路发送扫描 |
| 上位机 | [micro-ROS Agent](scripts/run_agent.sh) | 在 ROS 2 与 ESP32 之间传输 `/cmd_vel` 和 `/odom`，同时提供 Agent 发现服务 |
| 上位机 | [`m1c1_lidar`](ros2_packages/m1c1_lidar) | 接收雷达 UDP 数据，发布 `laser_link` 下的 `/scan` |
| 上位机 | [`fishbot_odometry`](ros2_packages/fishbot_odometry) | 将 `/odom` 的位姿广播为动态 TF |
| 上位机 | [`fishbot_description`](ros2_packages/fishbot_description) | 提供 URDF、模型坐标系和 RViz 展示配置 |

[查看数据流与 TF 图](#data-flow)

<a name="zh-bringup"></a>

### 上位机启动

安装 ROS 2 Humble、colcon 和相关 ROS 2 功能包后，在仓库根目录执行以下命令。实车联调还需要分别配置并烧录主控与雷达固件，使两块板能通过 Wi-Fi 与上位机通信。 [配置与构建说明](Introduction.md)

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --symlink-install
./scripts/build_agent.sh
./scripts/start_host.sh
```

启动脚本默认运行 Agent、雷达驱动、里程计 TF、RViz 和键盘遥控。在 RViz 中将 **Fixed Frame** 设为 `odom`，即可查看里程计轨迹。

<a name="en"></a>

## English

[Development status](#en-progress) · [System architecture](#en-architecture) · [Host bring-up](#en-bringup) · [Gallery](#gallery) · [简体中文](#zh)

MyProject is a ROS 2 Humble project for developing 2D LiDAR SLAM (simultaneous localization and mapping) and autonomous navigation on a physical FishBot differential-drive robot. It includes PlatformIO firmware and host-side ROS 2 packages for drive control, wheel odometry, laser scans, and RViz visualization.

<a name="en-progress"></a>

### Development status

- **Drive control**. The ESP32 receives `/cmd_vel` over micro-ROS and runs differential-drive kinematics, encoder-based PI speed control for both wheels, and speed ramps. The repository includes bench and on-floor motor tuning results. [Main controller firmware](ESP-firmware/MainProject/README.md) · [Tuning results](ESP-firmware/Experiment-MotorControl/GROUND_RESULTS.md)
- **Wireless communication and odometry**. The main controller supports Agent discovery and reconnection and publishes encoder-derived `/odom`. The host uses the message timestamps to broadcast the dynamic `odom → base_footprint` transform. The validation records cover on-device discovery, reconnection, and stationary odometry. [Hardware validation](ESP-firmware/MainProject/VALIDATION.md)
- **2D laser scans**. The ESP8266 reads the M1C1 Mini LiDAR and sends scans to the host over Wi-Fi UDP. The host driver reassembles them and publishes `/scan`. Hardware validation recorded approximately 10 Hz with 720 angular bins per revolution. [LiDAR validation](ESP-firmware/Laser_Firmware/VALIDATION.md)
- **Robot model and integration tools**. The project provides a URDF for the chassis, wheels, and sensor frames, plus an RViz configuration, keyboard teleoperation, and a host launch script. [Model documentation](ros2_packages/fishbot_description/README.md) · [Host launch script](scripts/start_host.sh)

**Next steps**. Calibrate the LiDAR mounting pose and wheel odometry in motion, integrate SLAM and localization to provide `map → odom`, then integrate Nav2 and validate autonomous navigation on the robot.

<a name="en-architecture"></a>

### System architecture

| Layer | Component | Responsibility |
| --- | --- | --- |
| Onboard | [ESP32 main controller](ESP-firmware/MainProject) | Receives velocity commands, controls both wheels, and publishes encoder odometry |
| Onboard | [ESP8266 LiDAR firmware](ESP-firmware/Laser_Firmware) | Reads serial LiDAR data and sends scans over a separate UDP link |
| Host | [micro-ROS Agent](scripts/run_agent.sh) | Bridges `/cmd_vel` and `/odom` between ROS 2 and the ESP32. Its launch script also runs the discovery service |
| Host | [`m1c1_lidar`](ros2_packages/m1c1_lidar) | Receives LiDAR UDP data and publishes `/scan` in `laser_link` |
| Host | [`fishbot_odometry`](ros2_packages/fishbot_odometry) | Broadcasts the pose from `/odom` as a dynamic transform |
| Host | [`fishbot_description`](ros2_packages/fishbot_description) | Provides the URDF, model frames, and RViz configuration |

[View the data flow and TF tree](#data-flow)

<a name="en-bringup"></a>

### Host bring-up

Install ROS 2 Humble, colcon, and the required ROS 2 packages, then run these commands from the repository root. To use the physical robot, configure and flash both boards and make sure they can reach the host over Wi-Fi. [Configuration and build notes](Introduction.md)

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --symlink-install
./scripts/build_agent.sh
./scripts/start_host.sh
```

The script starts the Agent, LiDAR driver, odometry TF, RViz, and keyboard teleoperation by default. Set the RViz **Fixed Frame** to `odom` to view the odometry trail.

<a name="data-flow"></a>

## 数据流与 TF / Data flow and TF

[中文架构](#zh-architecture) · [Architecture in English](#en-architecture) · [图片展示 / Gallery](#gallery)

```mermaid
flowchart LR
    Keyboard["键盘遥控 / Keyboard teleop"] -->|/cmd_vel| Agent["micro-ROS Agent"]
    Agent -->|Wi-Fi UDP| ESP32["ESP32 底盘 / Drive controller"]
    ESP32 -->|Wi-Fi UDP| Agent
    Agent -->|/odom| Odom["fishbot_odometry"]
    Agent -->|/odom| RViz["RViz"]
    Odom -->|/tf| RViz
    ESP8266["ESP8266 雷达 / LiDAR"] -->|Wi-Fi UDP| Lidar["m1c1_lidar"]
    Lidar -->|/scan| RViz
    Model["fishbot_description + robot_state_publisher"] -->|/tf and /tf_static| RViz
```

当前 TF 树 / Current TF tree

```text
odom
└── base_footprint          fishbot_odometry
    └── base_link           robot_state_publisher (URDF)
        ├── left_wheel
        ├── right_wheel
        ├── laser_link
        └── imu_link
```

<a name="gallery"></a>

## 图片展示 / Gallery

[简体中文](#zh) · [English](#en) · [查看图片目录 / Browse image files](show/)

### FishBot 实车 / Physical robot

![FishBot 双轮差速小车实物照片 / Physical FishBot differential-drive robot](show/realbot.jpg)

### URDF 机器人模型 / URDF robot model

![RViz 中的 FishBot 模型和坐标轴 / FishBot model and frame axes in RViz](show/urdf.png)

### 二维激光扫描 / 2D LiDAR scan

![RViz 中叠加在小车模型周围的激光扫描点 / Laser scan points around the robot model in RViz](show/lidar.png)

### 轮式里程计轨迹 / Wheel odometry trail

![RViz 俯视图中的里程计位姿箭头 / Top-down view of odometry pose markers in RViz](show/odom.png)

[简体中文](#zh) · [English](#en)
