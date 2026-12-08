# fishbot_imu

提供陀螺仪串口记录、无线转角采集，以及墙角转向实验的采集和离线拟合。入口与固件模式需要配套。

| 工具 | 数据源 |
| --- | --- |
| `record_gyro` | [ImuCalibration](../../ESP-firmware/ImuCalibration/README.md) 的 `imu_raw` 串口流 |
| `measure` | ImuCalibration 的 `fishbot` 环境发布的 `/imu/gyro_samples` |
| `publish_imu`、`yaw_trial` | 旧版实验固件的独立 IMU 话题和相关联调话题 |
| `yaw_fit` | 已录制的墙角转向 rosbag |

## 主控运行模式

主控在板内融合编码器与 IMU，经 `/odom` 提供航向角速度和积分后的姿态。上位机启动脚本直接转发对应的 TF。

旧版实验固件曾在 `/fishbot/_imu_samples` 发送带时间戳的陀螺仪批数据。处理该话题的旧记录时，可手动运行 `ros2 run fishbot_imu publish_imu`，得到 `/imu`。节点按相邻样本的实际时间差积分 Z 轴角速度，间隔超过 50 ms 时跳过该段。

## Step 5 静置采样

`record_gyro` 读取 ESP32 的 `imu_raw` 固件串口流，使用 115200 波特率。Step 5 的默认配置为预热 300 秒、采集三组，每组 60 秒，组间停录 2 秒。采集时保持小车静止，电机关闭。若设备已经预热，可设置 `warmup_s:=0.0`。固件支持的串口设备和传感器配置见 [ImuCalibration](../../ESP-firmware/ImuCalibration/README.md)。

从仓库根目录运行。将示例的 `/dev/ttyUSB0` 替换为实际 ESP32 串口，也可使用 `/dev/serial/by-id/` 下的稳定路径。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths ros2_packages/fishbot_imu --ignore-src -r -y
colcon build --base-paths ros2_packages --packages-select fishbot_imu --symlink-install
source install/local_setup.bash
ros2 run fishbot_imu record_gyro --ros-args \
  -p port:=/dev/ttyUSB0 \
  -p output_dir:="$PWD/data/imu"
```

每次运行创建一个 `step5_*` 目录，完整的三组分别写入 `static_01.csv`、`static_02.csv`、`static_03.csv`。采集中断时，当前组保留 `.csv.part` 后缀。MATLAB 可用 `readtable` 读取完整组。`timestamp_s` 为 ESP32 启动以来的秒数，`gyro_*_rad_s` 是固件输出的角速度，`gyro_*_raw` 为对应的有符号原始计数。各列保留固件精度和芯片坐标轴。既有静置记录和三轴零偏结果见 [IMU 归档](../../data/README.md#imu-静置零偏)。

节点发布 `/imu/data_raw` 和 `/imu/data_bias_corrected` 两个 `sensor_msgs/msg/Imu` 话题，分别提供原始角速度和减去三轴静态零偏后的角速度。两者采用相同的 ROS 接收时间，默认 `frame_id` 为 `imu_sensor`，表示物理芯片轴。姿态与线加速度为不可用，角速度协方差未知。Step 5 的 CSV 保存原始串口样本和 ESP32 时间戳，可用于重新估计零偏。

## Step 6 转角采集 GUI

主控使用 `ESP-firmware/ImuCalibration` 的 `fishbot` 环境，复用原有 Wi-Fi 配置和 micro-ROS Agent。采集时让小车使用电池供电，主控和电脑接入同一 Wi-Fi 网络。保持 Agent 运行，从 `MyProject` 根目录加载构建后的工作空间并打开 GUI：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
ros2 run fishbot_imu measure
```

若 Agent 尚未运行，在另一个终端启动 `./scripts/run_agent.sh`。GUI 按批接收 `/imu/gyro_samples`，小车仍通过 `/cmd_vel` 控制。从上方逆时针小幅试转，确认界面显示的角速度为正。若芯片 Z 朝下，启动时加 `--z-sign -1`，车体 Z 的显示和积分将反向。

原地旋转时令 `linear.x=0`。单圈建议 `angular.z=±0.8 rad/s`，三圈和五圈建议 `±1.5 rad/s`。正号为逆时针，负号为顺时针。到达参考线附近时发送零速度，停稳后确认实际累计角度。一次非零速度指令会在约五秒后超时，连续多圈可以使用现有遥控续发。

1. 对齐地面参考线，车辆静止时点击「开始测量」。显示「录制中」后再静止几秒，然后旋转。
2. 对齐参考线并停稳，保留几秒静止帧再点击「结束测量」。输入带正负号的实际累计角度，例如 `360` 或 `-1080`，然后点击「保存条目」。实验安排是 ±360°、±1080°、±1800°，每个有符号角度重复两次。
3. 默认保存到 `data/imu/step6/`，也可指定 `--output-dir`。再次从同一目录启动会恢复汇总。`trials.csv` 包含实测转角、去偏后的 Z 轴积分、采样起止时间、帧数、最大采样间隔、Z 轴原始峰值角速度及应用的零偏。`samples_file` 对应每次的逐帧 CSV。放弃或删除条目时保留逐帧 CSV，采集中断时保留 `.csv.part`。

逐帧 CSV 里的 `gyro_*_rad_s` 已从芯片三轴分别减去 `(0.024536, -0.049466, -0.012247)` rad/s，`gyro_*_raw_rad_s` 保存修正前的角速度，`gyro_*_raw` 保存原始计数。`imu_angle_rad` 使用实际 ESP32 帧间隔对去偏后的车体 Z 轴角速度做梯形积分。测量期间若相邻帧来自不同启动周期或间隔超过 50 ms，GUI 会中断该条并保留 `.csv.part`，避免跨缺失数据积分。

采完后可从汇总拟合比例因子：

```matlab
T = readtable('data/imu/step6/trials.csv');
k_z = T.angle_rad \ T.imu_angle_rad;
```

## 墙角航向角速度融合实验

[现有墙角试验](../../data/README.md#航向融合)可直接离线分析。下方的在线采集步骤需要提供纯编码器 `/odom` 和旧 IMU 批采样接口的实验固件。

上位机默认用相邻两次 `/odom` 的纯编码器航向差除以间隔，计算该区间的编码器平均角速度。对机体 Z 轴陀螺仪在同一区间做时间积分并取平均，再以实测 `|ω_imu|` 查权重。融合结果是 `ω_fused = (1 - α) ω_encoder + α ω_imu`，其中 `α = α_min + (α_max - α_min) |ω_imu| / (|ω_imu| + ω₀)`。拟合约束为 `0 ≤ α_min ≤ α_max ≤ 1`、`0.05 ≤ ω₀ ≤ 3.0 rad/s`。角速度以逆时针为正。

本节的双话题采集流程适用于提供纯编码器 `/odom` 和独立 IMU 样本的旧版实验固件。采集与在线发布默认使用 `encoder`，由上位机完成自适应融合。通过 USB 烧录主控后，用电池供电并通过 Wi-Fi 接入上位机。静止预检会检查实际话题是否符合模式 0。雷达通过现有 `/scan` 提供参考。

若要兼容旧版固定 20% IMU 的固件，采集时设置 `--odom-mode fixed20`，在线发布时设置 `-p odom_mode:=fixed20`。该模式按 `(ω_odom - 0.2 ω_imu) / 0.8` 近似恢复编码器分量。恢复精度受主控取样顺序和 Wi-Fi 丢样影响。旧固件使用瞬时角速度配对，模式 0 也可用 `yaw_fit --rate-method sample_rates` 回放这种旧配对方式。

在运行旧版实验固件时，从工程根目录启动上位机。实验期间只由采集程序发布 `/cmd_vel`。

```bash
./scripts/start_host.sh --without keyboard --without rviz
```

在另一个终端加载 ROS 环境后，手动启动旧话题转发 `ros2 run fishbot_imu publish_imu`。实验采集终端也需要加载 ROS 环境。将车放在两面垂直且无遮挡的墙前，车身与两面墙各留约 0.4–0.8 m，并保持原地旋转有足够空间。开机后让小车停稳，再运行预检。预检只读话题并检查墙角几何。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 run fishbot_imu yaw_trial check
```

每次执行一条试次，停车后再检查位置与空隙。正速度左转，负速度右转。`--angle` 是指令速度乘时长对应的名义角度，真实转角由雷达测量。脚本按时发送零速度，发现话题失联、其他速度发布者、雷达近距离回波或达到 IMU 行程上限时结束试次。Ctrl-C 可中止并保留已录数据。需要延长高速恒速段时，可用 `--until-angle 60` 让程序在 IMU 积分达到目标或 3.35 秒计时上限时停车。真实转角仍由雷达参考给出。

```bash
session="$PWD/data/yaw_fusion/$(date +%Y-%m-%d_%H%M%S)_corner"
ros2 run fishbot_imu yaw_trial turn "$session/train_low_left" \
  --phase train --rate 0.35 --angle 35
```

初次试转后，以 ±0.35、±0.65、±1.20 rad/s 分别采集，建议三个速度档的名义角度为 35°、50°、60°。每个速度方向组合至少录一次训练和一次独立验证，使用不同目录名和 `--phase`。可交错左右方向并在每次转动之间确认墙角仍清晰。每个试次保存 `/odom`、`/imu`、`/scan` 和自己的 `/cmd_vel` 指令。

离线处理独立拟合前后静止扫描里的两条墙线，由墙角方位差给出真实转角。每条墙线用跨扫描反复出现的长线段重新拟合，排除柱子等短回波及行人走动的瞬时回波。报告中的 `persistent_wall_cells` 给出两面墙各自的持久支撑段数。配对、停稳、参考角方向和墙角平移检查失败的试次会列入拒收。模型只用训练组拟合，报告在独立试次上对比纯编码器、纯 IMU、固定 20%、训练得到的最佳固定权重和自适应权重。报告包含各次角误差、总转角 RMSE、静止角速度 RMS，以及 `ω₀` 是否缺乏约束。总转角误差检验的是角速度积分。雷达帧内缺少逐光束时间，报告无法判断运动时每一瞬间的角速度误差。

```bash
ros2 run fishbot_imu yaw_fit "$session" --report "$session/fit.json"
ros2 run fishbot_imu yaw_rate --ros-args -p fit_report:="$session/fit.json"
ros2 topic echo /fishbot/yaw_rate --field twist.angular.z
```

在线结果是 `geometry_msgs/msg/TwistStamped`，使用 `base_footprint`。同窗平均结果带区间末端时间戳。无成对有效样本时跳过该次发布。拟合报告保存配对方法，在线节点读取并使用同一方法。无拟合报告时，节点使用初始参数 `(α_min, α_max, ω₀) = (0, 0.95, 0.4 rad/s)`。旧包可用 `yaw_fit <旧实验目录> --legacy` 回放其独立诊断和已存雷达参考，结果用于回归检查。
