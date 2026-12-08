# FishBot 实车建图与自主导航 / FishBot Mapping and Navigation

MyProject 是一套运行在 FishBot 双轮差速小车上的 ROS 2 Humble 工程。小车可以在室内遥控采集雷达与里程计数据，用二维激光 SLAM 建图，再用保存的地图自主导航。上位机接收 RViz 中设定的目标并规划路线，车载 ESP32 闭环控制左右轮。仓库保留了两处场地的实车演示，以及从电机调参到航向融合的原始记录。

MyProject brings indoor mapping and autonomous navigation to a physical FishBot differential-drive robot running ROS 2 Humble. The robot collects LiDAR and odometry data during teleoperation, builds a 2D map with SLAM, and navigates using the saved map. The host plans a route to a goal set in RViz, and the onboard ESP32 controls the two wheels in closed loop. The repository includes field demonstrations at two sites and raw experiment data from motor tuning through heading fusion.

| FishBot 实车 / Physical robot | RViz 中的 URDF 模型 / URDF model in RViz |
| :---: | :---: |
| <img src="show/realbot.jpg" width="410" alt="FishBot 实车，顶部安装二维激光雷达 / FishBot with its top-mounted 2D LiDAR"> | <img src="show/urdf.png" width="410" alt="包含底盘、车轮和传感器坐标轴的 URDF 模型 / URDF model with the chassis, wheels, and sensor axes"> |

## 实地演示 / Field demonstrations

两处场地都位于新加坡南洋理工大学（NTU）North Spine 五层。每处各展示一段现场实拍和一段 RViz 录屏，可以对照小车在真实环境中的运动与上位机看到的地图和导航信息。

Both sites are on Level 5 of North Spine at Nanyang Technological University (NTU), Singapore. Each site has a camera view and an RViz recording so the robot's motion can be seen alongside the map and navigation display.

### Metis 阅览室 / Metis Reading Room

`Metis` 是 Metis Reading Room（NS）。阅览室里的桌椅将空间分成多条通道，RViz 视图可以看到房间边界以及家具在代价地图中形成的障碍和膨胀区域。两段 GIF 均为 4 倍速。

`Metis` is the Metis Reading Room (NS). Desks and chairs divide the room into aisles. The RViz recording shows the room boundaries and the obstacle and inflation regions around the furniture. Both GIFs play at 4× speed.

| 现场实拍 / Camera view | RViz 导航 / Navigation in RViz |
| :---: | :---: |
| <img src="show/metis_real_fast.gif" width="232" alt="FishBot 在 Metis 阅览室内行驶，4 倍速 / FishBot driving inside the Metis Reading Room at 4× speed"> | <img src="show/metis_rviz_fast.gif" width="540" alt="Metis 阅览室的 RViz 导航录屏，4 倍速 / RViz navigation in the Metis Reading Room at 4× speed"> |

### TR 教室外侧走廊 / TR Corridor

`TRcorridor` 是 Metis Reading Room 旁边四间 Tutorial Room 外侧的走廊。平面图上依次标有 Tutorial Room +2、+4、+6 和 +8（NS）。实拍展示了小车沿走廊行驶，横向 RViz 画面保留了长走廊与沿线凹入区域的形状。两段 GIF 均为 10 倍速。

`TRcorridor` is the hallway outside the four tutorial rooms next to the Metis Reading Room. The floor plan labels them Tutorial Room +2, +4, +6, and +8 (NS). The camera shows the robot driving along the hallway. The wide RViz view preserves the shape of the corridor and its recesses. Both GIFs play at 10× speed.

| 走廊实拍 / Corridor camera view | NTU North Spine 五层平面图局部 / North Spine Level 5 floor-plan excerpt |
| :---: | :---: |
| <img src="show/tr_real_fast.gif" width="258" alt="FishBot 在 Tutorial Room 外走廊内行驶，10 倍速 / FishBot driving along the tutorial-room corridor at 10× speed"> | <img src="show/ntu_north_spine_level_5.png" width="202" alt="NTU North Spine 五层，Metis 阅览室与相邻四间 Tutorial Room / Level 5 of NTU North Spine, with the Metis Reading Room and four adjacent tutorial rooms"> |

![TR 走廊 RViz 导航录屏，10 倍速 / RViz navigation along TR Corridor at 10× speed](show/tr_rviz_fast.gif)

## 车端与上位机 / Robot and host

| 组件 / Component | 职责 / Role |
| --- | --- |
| **ESP32 主控 / Drive controller** | 通过 micro-ROS 接收 `/cmd_vel`，将车身速度换算成左右轮目标速度。独立的 50 Hz 控制任务读取编码器并更新 PI 调速，另以目标频率 20 Hz 发布融合后的 `/odom`。<br>Receives `/cmd_vel` over micro-ROS and converts body velocity to wheel-speed targets. A dedicated 50 Hz task reads the encoders and updates the PI controllers, while fused `/odom` is published at a target rate of 20 Hz. |
| **M1C1 Mini 雷达与 ESP8266 / LiDAR and ESP8266** | ESP8266 从串口接收雷达数据，分圈、校验后经独立的 Wi-Fi UDP 链路发给 `m1c1_lidar`。驱动组包并发布 `/scan`。实机记录约为 10 Hz，每圈划分为 720 个角格。<br>The ESP8266 reads the LiDAR over serial, checks the data, and sends each revolution to `m1c1_lidar` over a separate Wi-Fi UDP link. The driver reassembles the data and publishes `/scan`. Hardware tests recorded about 10 Hz with 720 angular bins per revolution. |
| **ROS 2 上位机 / ROS 2 host** | micro-ROS Agent 桥接 ESP32 的速度与里程计话题。`fishbot_odometry` 按 `/odom` 中的采样时间广播动态 TF，`fishbot_description` 提供底盘、车轮、雷达和 IMU 的模型坐标系。<br>The micro-ROS Agent bridges the ESP32 velocity and odometry topics. `fishbot_odometry` broadcasts the dynamic transform using the sample timestamp in `/odom`, and `fishbot_description` supplies the chassis, wheel, LiDAR, and IMU frames. |

```mermaid
flowchart LR
    Input["Nav2 / 键盘遥控 · Teleop"] -->|/cmd_vel| Agent["micro-ROS Agent"]
    Agent -->|Wi-Fi UDP| Drive["ESP32 · 底盘 / Drive"]
    Drive -->|Wi-Fi UDP| Agent
    Agent -->|/odom| Odom["fishbot_odometry"]
    Odom -->|odom TF| Host["SLAM Toolbox / AMCL / Nav2"]
    Sensor["M1C1 · ESP8266"] -->|Wi-Fi UDP| Lidar["m1c1_lidar"]
    Lidar -->|/scan| Host
    Model["URDF · 机器人模型 / Robot model"] -->|sensor TF| Host
```

主控与 Agent 校时后给里程计加上编码器的采样时间戳，上位机沿用同一位姿和时间来发布 `odom → base_footprint`。建图时由 SLAM Toolbox 提供 `map → odom`，使用已保存地图导航时由 AMCL 提供这一变换。雷达、IMU 和车轮的安装关系由 URDF 描述。

After synchronizing its clock with the Agent, the controller timestamps odometry at encoder acquisition. The host uses that pose and timestamp for `odom → base_footprint`. SLAM Toolbox provides `map → odom` during mapping, and AMCL provides it when navigating on a saved map. The URDF describes where the LiDAR, IMU, and wheels are mounted.

```text
map → odom → base_footprint → base_link
                                 ├── laser_link
                                 ├── imu_link
                                 ├── left_wheel
                                 └── right_wheel
```

| 现场雷达回波 / Live LiDAR returns | 里程计位姿轨迹 / Odometry pose trail |
| :---: | :---: |
| <img src="show/lidar.png" width="410" alt="RViz 中叠加在 FishBot 模型周围的激光回波 / LiDAR returns around the FishBot model in RViz"> | <img src="show/odom.png" width="410" alt="RViz 俯视图中的底盘轨迹和朝向箭头 / Top-down view of the robot's position trail and heading arrows in RViz"> |

## 从建图到自主导航 / From mapping to navigation

建图模式下，低速遥控小车经过场地。SLAM Toolbox 用 `/scan`、里程计和 TF 做扫描匹配与闭环，生成 5 cm 分辨率的二维栅格地图。地图以 YAML 和 PGM 成对保存。导航模式下，Map Server 加载其中一张地图，AMCL 用实时雷达和里程计在地图上定位。

In mapping mode, the operator drives the robot through the site at low speed. SLAM Toolbox uses `/scan`, odometry, and TF for scan matching and loop closure, producing a 2D occupancy grid at 5 cm resolution. Each map is saved as a YAML and PGM pair. In navigation mode, Map Server loads the selected map, and AMCL localizes the robot using live LiDAR and odometry.

全局与局部代价地图均融合静态地图与实时雷达。全局地图使用带余量的圆形包络，让 Smac 2D A* 在路径长度和障碍物净空之间权衡。局部地图在 `odom` 下随车滚动，用带余量的底盘多边形检查近车空间。Regulated Pure Pursuit 跟踪全局路径，按转弯曲率、附近障碍和离目标的距离调整速度。

Both costmaps combine the static map with live LiDAR. The global costmap uses a padded circular footprint so Smac 2D A* can weigh path length against obstacle clearance. The local costmap rolls with the robot in `odom`, using a padded chassis polygon to check nearby clearance. Regulated Pure Pursuit tracks the global path and adjusts speed for curvature, nearby obstacles, and the approach to the goal.

| 导航配置 / Navigation settings | 当前值 / Current values |
| --- | --- |
| 全局代价地图 / Global costmap | 0.05 m 栅格，0.60 m 膨胀半径 / 0.05 m cells, 0.60 m inflation radius |
| 局部代价地图 / Local costmap | 4 m × 4 m 滚动窗口，0.025 m 栅格，0.33 m 膨胀半径 / 4 m × 4 m rolling window, 0.025 m cells, 0.33 m inflation radius |
| 导航车速 / Navigation speed | 0.30 m/s 巡航目标，0.85 rad/s 最大角速度 / 0.30 m/s cruise target, 0.85 rad/s angular speed limit |
| 目标容差 / Goal tolerances | 0.10 m 位置，0.18 rad 航向 / 0.10 m position, 0.18 rad heading |

Nav2 生成的速度先经过平滑器，再交给 Collision Monitor 检查近车停车区，最后由 `nav_velocity_guard` 发布到 `/cmd_vel`。雷达、里程计或已检查的速度指令超时，上位机便发送零速。车载控制器另有独立的指令超时逻辑，连续 5 秒未收到新的有效指令时撤去电机驱动。

Nav2 sends velocity through the smoother and the Collision Monitor, which checks a stop zone around the robot. The `nav_velocity_guard` then publishes to `/cmd_vel`. It sends zero velocity if the scan, odometry, or checked command goes stale. The onboard controller also disables motor output if it receives no new valid command for five seconds.

### 走廊代价地图诊断 / Corridor costmap diagnostics

走廊的实测快照可以检查墙边的膨胀区，也能对照扫描中哪些角格反复缺测。驱动保留实测 `/scan`，在有效回波之间的角间隙足够窄、两侧距离接近时，通过 `/scan/gap_clearing` 提供补充清障射线。代价地图用这路射线清除间隙中残留的障碍栅格。

The recorded corridor data shows the inflation bands along walls and reveals which angular bins repeatedly lack returns. The driver preserves the original `/scan` and publishes supplemental rays on `/scan/gap_clearing` for narrow gaps bracketed by returns at similar distances. The costmaps use these rays to clear stale obstacle cells in those gaps.

![TR 走廊的全局代价地图及各类代价值占比 / Recorded TR Corridor costmap and distribution of cell costs](data/navigation/2026-12-08_costmap/figures/global_costmap_extent_and_cost_classes.png)

![53 帧扫描的距离分布和各角格有效回波比例 / Ranges and per-bin return coverage across 53 LiDAR scans](data/navigation/2026-12-08_costmap/figures/navigation_lidar_range_and_beam_coverage.png)

## 标定与实车测量 / Calibration and on-robot measurements

### 轮速控制 / Wheel-speed control

轮速调参从悬空台架测试开始，随后在地面比较阶跃响应、稳态误差和 PWM 裕量。主控沿用地面试验选出的双轮 PI 增益 `Kp = 400`、`Ki = 900`，以及 `0.30 m/s²` 的轮速参考斜坡。斜坡对比图中，直接给出 0.40 m/s 的阶跃时，PWM 一开始达到上限。加入参考斜坡后，两轮的起步轮速和 PWM 逐步上升。

Wheel-speed tuning started with the wheels off the ground and then compared step response, steady-state error, and PWM headroom on the floor. The drive firmware uses the resulting PI gains of `Kp = 400` and `Ki = 900` on both wheels, with a `0.30 m/s²` ramp on the wheel-speed reference. In the startup comparison, the direct step to 0.40 m/s initially saturates PWM. The ramp produces a gradual rise in wheel speed and PWM.

![相同 PI 参数下，0.40 m/s 起步的阶跃和斜坡对比 / Step and ramp startup at 0.40 m/s with the same PI gains](data/motor_control/2026-11-15/figures/startup_ramp_comparison.png)

在第 12 次地面试验中，0.40 m/s 目标阶段最后一秒的左右轮均速分别为 0.39984 和 0.39986 m/s，PWM 约为 95%。六档地面试验还显示，0.45 m/s 档的输出已经接近 100%，几乎用完了当时的 PWM 裕量。

In ground trial 12, the left and right wheels averaged 0.39984 and 0.39986 m/s over the last second of the 0.40 m/s stage, with PWM around 95%. In the six-speed ground series, PWM approached 100% at the 0.45 m/s setting, leaving little output headroom in that test.

![第 12 次地面试验的轮速指令、内部参考、编码器反馈和 PWM / Command, ramp reference, encoder feedback, and PWM in ground trial 12](data/motor_control/2026-11-15/figures/ground_trial_12_wheel_speed_and_pwm.png)

![六档地面试验最后一秒的轮速、误差和 PWM / Wheel speed, error, and PWM over the last second at six ground-test speeds](data/motor_control/2026-11-15/figures/ground_speed_tracking_last_second.png)

### 差速里程计 / Differential-drive odometry

标定工具录制左右轮的编码器增量，并随每个试次记录人工测量的距离和累计转角。用 12 个距离测量和 24 个转角测量联合最小二乘拟合，得到左、右轮每计数的行程分别为 `1.064374 × 10⁻⁴` m 和 `1.056711 × 10⁻⁴` m，有效轮距为 **0.16367 m**。图中标定样本的拟合 RMSE 为 **2.93 mm**（距离）和 **2.39°**（累计转角）。

The calibration tool records encoder counts for both wheels alongside manually measured travel and total heading change for each trial. A joint least-squares fit to 12 distance measurements and 24 turn measurements yielded `1.064374 × 10⁻⁴` m per tick on the left, `1.056711 × 10⁻⁴` m per tick on the right, and an effective track width of **0.16367 m**. On the calibration samples shown below, the fit RMSE is **2.93 mm** for distance and **2.39°** for total heading change.

![差速里程计的距离和转角拟合与逐试次残差 / Distance and turn-angle fits and per-trial residuals for differential-drive odometry](data/odometry/figures/odometry_calibration_fit_and_residuals.png)

### 陀螺仪静置零偏 / Stationary gyroscope bias

对车载 LSM6DS3TR-C 做了三次约一分钟的静置采样，筛除异常数据后用 17,982 条记录估计三轴零偏。芯片 Z 轴的静置零偏为 `−0.012247 rad/s`，约为 `−0.702°/s`。固件先从采样值中扣除零偏，再把角速度用于航向积分。图中左侧是去偏波形，右侧是三次测量的均值对比。

Three recordings of about one minute each were collected with the onboard LSM6DS3TR-C at rest. After outlier filtering, 17,982 samples were used to estimate the bias on all three axes. The stationary bias on the chip's Z axis was `−0.012247 rad/s`, or about `−0.702°/s`. The firmware subtracts the bias before integrating the yaw rate. The plot shows the corrected traces on the left and the mean estimates from each recording on the right.

![三次静置记录的陀螺仪波形、异常样本和零偏重复性 / Gyroscope traces, outliers, and bias repeatability across three stationary recordings](data/imu/static_bias/figures/gyro_static_bias_and_repeatability.png)

### 编码器与 IMU 航向融合 / Encoder and IMU heading fusion

墙角转向试验用起止两段静止雷达扫描拟合两面墙。墙线方位的变化给每次转向提供了一个独立于编码器和 IMU 的参考角度。训练组据此选出 **91.27% 的 IMU 权重**。主控将陀螺仪角速度按编码器采样区间取均值，再与编码器角速度加权并积分得到航向。该区间缺少足够的 IMU 样本时，使用编码器角速度继续积分。

The corner-turn experiment fits two walls from stationary LiDAR scans taken before and after each turn. The change in wall orientation gives a reference angle independent of the encoders and IMU. Fitting on the training set selected an **IMU weight of 91.27%**. The controller averages the gyroscope rate over each encoder interval, blends it with the encoder yaw rate, and integrates the result. If an interval lacks sufficient IMU samples, the controller integrates the encoder yaw rate for that interval.

<img src="data/yaw_fusion/2026-12-08_preflight/figures/corner_preflight_lidar_returns.png" width="560" alt="墙角预检的静止雷达回波与两条墙线 / Stationary preflight LiDAR returns showing the two walls used for the corner-turn reference">

固定权重后，用四档角速度、左右各一次的独立试次检查结果。下表是这 8 次转向相对雷达参考的累计转角 RMSE。图表还保留了静止角速度噪声和每次转向的有符号误差。

With the weight fixed, the fit was checked on eight separate turns covering left and right at four commanded angular speeds. The table reports the total turn-angle RMSE against the LiDAR reference for those eight turns. The figures also show yaw-rate noise at rest and the signed error of each turn.

| 航向角速度来源 / Yaw-rate source | 累计转角 RMSE / Total turn-angle RMSE |
| --- | ---: |
| 纯编码器 / Encoder only | 1.517° |
| 早期 20% IMU 权重 / Earlier 20% IMU weight | 1.195° |
| 纯 IMU / IMU only | 0.414° |
| 当前 91.27% IMU 权重 / Current 91.27% IMU weight | **0.366°** |

![各阶段的累计转角误差及静止角速度噪声 / Turn-angle error and yaw-rate noise at rest across the experiment sets](data/yaw_fusion/2026-12-08_191007_corner_encoder/figures/yaw_fusion_angle_error_and_stationary_noise.png)

![独立确认中各档角速度左右转向的有符号误差 / Signed error for independent left and right turns at each commanded angular speed](data/yaw_fusion/2026-12-08_191007_corner_encoder/figures/yaw_confirmation_error_by_turn.png)

## 构建与启动 / Build and run

### 首次准备 / First-time setup

以下命令从仓库根目录执行，使用 Ubuntu 22.04 和 ROS 2 Humble 桌面环境。先准备好 rosdep 和 PlatformIO Core。两块板通过 2.4 GHz Wi-Fi 接入上位机所在的局域网。在两个固件工程的 `include/` 下，根据 `WifiSecrets.example.hpp` 创建 `WifiSecrets.hpp` 并填写网络参数。雷达另有 `UpdateSecrets.example.hpp`，用于创建本地的 `UpdateSecrets.hpp`。

Run the commands below from the repository root on Ubuntu 22.04 with ROS 2 Humble Desktop. Set up rosdep and PlatformIO Core first. Connect both boards via 2.4 GHz Wi-Fi to the host's local network. In each firmware project's `include/` directory, create `WifiSecrets.hpp` from `WifiSecrets.example.hpp` and fill in the network settings. The LiDAR firmware also supplies `UpdateSecrets.example.hpp` for the local `UpdateSecrets.hpp`.

```bash
source /opt/ros/humble/setup.bash
sudo apt install build-essential cmake git libspdlog-dev python3-colcon-common-extensions \
  ros-humble-slam-toolbox ros-humble-teleop-twist-keyboard
rosdep install --from-paths ros2_packages --ignore-src --rosdistro humble \
  --skip-keys ament_python -y
colcon build --base-paths ros2_packages --symlink-install
./scripts/build_agent.sh
```

用 PlatformIO 分别构建 ESP32 主控（`fishbot`）和 ESP8266 雷达（`esp12e`），再按两处固件目录中 `README.md` 的说明连接 USB 并烧录。雷达转接板需按文档切换烧录与运行跳线。上位机启动时，Agent 和雷达驱动默认使用 UDP `8888`、`8889`，Agent 的自动发现服务使用 `8890`。

Build the ESP32 controller (`fishbot`) and ESP8266 LiDAR firmware (`esp12e`) separately with PlatformIO, then follow each firmware directory's `README.md` for USB flashing. The LiDAR adapter uses different jumper settings for flashing and operation. The host uses UDP ports `8888` for the Agent and `8889` for the LiDAR by default. Agent discovery runs on `8890`.

```bash
(cd ESP-firmware/MainProject && pio run -e fishbot)
(cd ESP-firmware/Laser_Firmware && pio run -e esp12e)
```

### 遥控、建图与地图导航 / Teleoperation, mapping, and saved-map navigation

在各次运行之间用 **Ctrl-C** 结束当前启动。首次可以先加 `--check` 检查运行环境和端口，再选择所需模式。普通遥控使用 `odom` 作为 RViz 固定坐标系，建图和导航模式使用 `map`。

Stop the active launch with **Ctrl-C** before switching modes. Add `--check` to check the environment and ports on the first run. RViz uses `odom` as the fixed frame during teleoperation and `map` during mapping and navigation.

| 模式 / Mode | 从仓库根目录执行 / Run from the repository root |
| --- | --- |
| 遥控与传感器查看 / Teleoperation and sensor display | `./scripts/start_host.sh` |
| 实车 SLAM 建图 / On-robot SLAM | `./scripts/start_host.sh --slam` |
| 使用 Metis 地图导航（默认） / Navigate on the Metis map (default) | `./scripts/start_host.sh --nav` |
| 使用 TR 走廊地图导航 / Navigate on the TR Corridor map | `./scripts/start_host.sh --nav --map maps/TRcorridor/fishbot_map.yaml` |

建图时可以用 `i` 和 `,` 控制前进与后退，`j` 和 `l` 左右转向，`k` 或空格发送零速。地图绘制完成后保持 SLAM 运行，在另一个终端保存地图。以下示例写入新的场地目录。

During mapping, use `i` and `,` to drive forward and backward, `j` and `l` to turn, and `k` or Space to send zero velocity. Once the map is ready, leave SLAM running and save it from another terminal. This example writes to a new site directory.

```bash
source /opt/ros/humble/setup.bash
mkdir -p maps/new_site
ros2 run nav2_map_server map_saver_cli --fmt pgm -f "$PWD/maps/new_site/fishbot_map"
```

导航时先在 RViz 用 **2D Pose Estimate** 标出车的位置和朝向。等导航进入 **active** 状态并确认扫描点与附近墙线对齐，再用 **Nav2 Goal** 下发目标。导航模式会关闭键盘遥控。

For navigation, use **2D Pose Estimate** in RViz to set the robot's initial position and heading. Wait for navigation to become **active** and check that the LiDAR points align with nearby walls before sending a **Nav2 Goal**. Navigation mode disables keyboard teleoperation.

## 工程与实验归档 / Repository and experiment archive

```text
ESP-firmware/
├── MainProject/              ESP32 底盘固件 / ESP32 drive firmware
├── Laser_Firmware/           ESP8266 雷达固件 / ESP8266 LiDAR firmware
├── ImuCalibration/           IMU 标定 / IMU calibration
├── OdometryCalibration/      编码器标定 / Encoder calibration
├── Experiment-MotorControl/  轮速控制实验 / Wheel-speed experiments
└── Experiment-microros/      micro-ROS 通信实验 / micro-ROS experiments
ros2_packages/
├── fishbot_description/      URDF、网格与 RViz / URDF, meshes, and RViz
├── fishbot_odometry/         里程计 TF / Odometry TF
├── m1c1_lidar/               雷达 UDP 驱动 / LiDAR UDP driver
├── fishbot_navigation/       Nav2 启动、参数与行为树 / Nav2 launch, parameters, and behavior trees
├── fishbot_odom_calibration/  里程计测量工具 / Odometry measurement tool
└── fishbot_imu/              IMU 采集与航向分析 / IMU logging and heading analysis
config/                      SLAM 参数与 RViz 配置 / SLAM parameters and RViz layout
maps/                        Metis 与 TR 走廊地图 / Metis and TR Corridor maps
scripts/                     启动、Agent 与测试 / Bring-up, Agent, and tests
show/                        实拍、RViz 截图和演示 GIF / Photos, RViz captures, and demonstration GIFs
data/                        原始记录、分析和图表 / Raw records, analyses, and figures
references/                  硬件资料 / Hardware references
```

`data/README.md` 记录了原始数据和图表的对应关系。按实验查看 `data/motor_control/`、`data/odometry/`、`data/imu/`、`data/yaw_fusion/` 和 `data/navigation/`，可以找到相应的 CSV、ROS bag、拟合报告或代价地图快照。上位机运行日志写在由 Git 忽略的 `data/local/host/`。

`data/README.md` indexes the figures and their source data. The experiment directories under `data/motor_control/`, `data/odometry/`, `data/imu/`, `data/yaw_fusion/`, and `data/navigation/` contain the corresponding CSVs, ROS bags, fit reports, or costmap snapshots. Host runs write their logs to the Git-ignored `data/local/host/` directory.

可用 `data/odometry/analysis/fit_odometry_ols.m` 和 `data/imu/static_bias/analysis/static_bias.m` 复算轮速比例、有效轮距和陀螺仪零偏。航向归档中的 `fit_aligned.json` 和 `confirmation_report.json` 分别记录权重拟合及独立确认结果，并列出拒收试次及原因。

Use `data/odometry/analysis/fit_odometry_ols.m` and `data/imu/static_bias/analysis/static_bias.m` to recompute the wheel distance per tick, effective track width, and gyroscope biases. The yaw experiment's `fit_aligned.json` and `confirmation_report.json` record the weight fit and independent confirmation, including the rejected trials and reasons.
