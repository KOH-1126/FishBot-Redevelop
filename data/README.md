# FishBot 实验数据

| 类别 | 数据与结果 |
| --- | --- |
| [电机轮速调参](#电机轮速调参) | 台架和地面遥测、试验参数、逐阶段指标 |
| [IMU 静置零偏](#imu-静置零偏) | 三轴陀螺仪原始记录、零偏估计、重复性 |
| [里程计标定](#里程计标定) | 测量 CSV、SQLite 数据库、ROS bag、最小二乘拟合 |
| [航向融合](#航向融合) | 墙角转向的试次、独立确认报告和静止雷达预检 |
| [导航诊断](#导航诊断) | Nav2 全局代价地图、雷达帧和代价地图诊断参数 |
| [本机运行记录](#本机运行记录) | 上位机和构建日志、固件备份、后续采集 |

历史文件按实验归档。原始样本保存在 `raw/` 或原有试次目录，图表保存在同一批次的 `figures/`。持续写入的本机日志、临时采集和固件备份放在 `local/`。ROS bag 的目录结构保留，可用 `ros2 bag info <bag目录>` 查看话题和消息数。

## 电机轮速调参

[2026-11-15 控制实验](motor_control/2026-11-15/README.md)包含开环、PI 闭环、地面阶跃和速度斜坡数据。`manifest.json` 对应历史文件及其 SHA-256。

- [0.40 m/s 斜坡试验的轮速与 PWM](motor_control/2026-11-15/figures/ground_trial_12_wheel_speed_and_pwm.png)绘制试次 12 的指令、内部参考、左右轮测量值及输出限幅。横轴采用设备时间，以指令起点为零。
- [六档地面轮速跟踪](motor_control/2026-11-15/figures/ground_speed_tracking_last_second.png)从 `stage_summary.csv` 读取试次 05–10 各正速度阶段最后一秒的均速、误差和 PWM。

## IMU 静置零偏

[三组原始记录](imu/static_bias/raw/)保留芯片轴、时间戳和原始计数。[零偏结果](imu/static_bias/analysis/gyro_static_bias_summary.txt)和 [MATLAB 脚本](imu/static_bias/analysis/static_bias.m)一并归档。

- [去偏波形与重复性](imu/static_bias/figures/gyro_static_bias_and_repeatability.png)按原 MATLAB 口径以每批次各轴的 6 倍缩放 MAD 筛查离群行，再用保留样本的合并均值估计三轴零偏。空心圈标出被筛查的样本。

## 里程计标定

[测量 CSV](odometry/raw/odometry_calibration_trials.csv)含 24 个试次。[数据库和 ROS bag 副本](odometry/raw/recording_session/)保留了采集 GUI 的原目录关系，可用 CSV 中的 `bag_name` 在 `bags/` 下定位逐帧记录。

- [差速里程计拟合与残差](odometry/figures/odometry_calibration_fit_and_residuals.png)使用与 [MATLAB 脚本](odometry/analysis/fit_odometry_ols.m)一致的距离和航向联合拟合。距离列中恰为 `-1` 的值按缺失处理。

## 航向融合

[2026-12-08 墙角转向实验](yaw_fusion/2026-12-08_191007_corner_encoder/)保留训练、验证、确认及未完成的试次。每个试次由 `trial.json` 和 `bag/` 组成，接受与拒收理由见各报告。

- [总转角误差与静止角速度噪声](yaw_fusion/2026-12-08_191007_corner_encoder/figures/yaw_fusion_angle_error_and_stationary_noise.png)使用 `fit_aligned.json` 和 `confirmation_report.json` 中的训练、验证和独立确认指标。
- [独立确认的逐试次转角误差](yaw_fusion/2026-12-08_191007_corner_encoder/figures/yaw_confirmation_error_by_turn.png)按指令角速度比较八个有效试次相对雷达参考的有符号误差。
- [静置预检的墙角雷达回波](yaw_fusion/2026-12-08_preflight/figures/corner_preflight_lidar_returns.png)使用预检快照保存的束角和量程，将有效回波转换到传感器平面。

## 导航诊断

[2026-12-08 代价地图诊断](navigation/2026-12-08_costmap/)保留 NumPy 快照、诊断参数和当时的对比图。启动方式与参数入口见[导航功能包](../ros2_packages/fishbot_navigation/README.md)。

- [全局代价地图与栅格分布](navigation/2026-12-08_costmap/figures/global_costmap_extent_and_cost_classes.png)使用快照的原点、分辨率和代价值，显示地图范围和各类栅格占比。
- [雷达量程与角格覆盖率](navigation/2026-12-08_costmap/figures/navigation_lidar_range_and_beam_coverage.png)显示 53 帧采样的有限距离及逐束有效帧比例，横轴沿用原始角格索引。

## 本机运行记录

`local/` 由 Git 忽略，归档后的内容保存在本机。

| 路径 | 内容 |
| --- | --- |
| `local/host/` | 上位机启动日志，`start_host.sh` 继续写入此目录 |
| `local/colcon/` | 已归档的工作区构建和包列表日志 |
| `local/firmware/` | 串口、构建、烧录记录及固件和 Flash 备份 |
| `local/ros_launch/`、`local/navigation/` | 临时 ROS 联调与代价地图诊断日志 |
| `local/motor_control/captures/`、`local/lidar/` | 后续电机遥测和雷达验收报告的输出位置 |
| `local/odom_calibration/` | 里程计标定 GUI 可通过 `--data-dir` 使用的项目内采集目录 |
