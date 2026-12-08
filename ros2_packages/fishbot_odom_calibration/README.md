# FishBot 里程计标定测量工具

在 ROS 2 Humble 桌面上记录左右轮编码器数据和人工测量值。小车主控使用 [OdometryCalibration](../../ESP-firmware/OdometryCalibration/README.md) 工程发布 `/wheel_ticks`。

## 构建与启动

从仓库根目录执行以下命令。

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --packages-select fishbot_odom_calibration --symlink-install
source install/setup.bash
ros2 run fishbot_odom_calibration measure
```

系统需安装 `python3-tk`、`ros-humble-rosbag2-py` 和 `ros-humble-rosbag2-storage-default-plugins`。如 Agent 尚未运行，在另一个终端运行 `./scripts/run_agent.sh`。

## 测量与管理

1. 小车停稳后点「开始测量」。等界面显示「录制中」，再通过遥控或手推移动小车。
2. 小车重新停稳后点「结束测量」。界面显示这段 rosbag 的首末帧计数差。填写实测的有符号距离（m）和累计车身转角（度），再点击「保存条目」。前进与逆时针为正。原地转两圈应填 `720` 或 `-720`，实际为零的量填 `0`。
3. 选中一行可删除这一条。记录自动保存并分页显示，可继续添加测量。「导入 CSV」会追加条目，有相同 `trial_id` 的条目只保留一份。仅包含 `left_ticks,right_ticks,distance_m,angle_deg` 四列的文件也可以导入。
4. 点击「导出 CSV…」选择保存位置，导出全部记录。出现超过 1 秒的编码器采样中断或主控重启时，本次录制会标记为失败，此时可重新测量。

## 数据保存与导出

数据库和每次录制的 SQLite rosbag 默认保存在 `~/.local/share/fishbot_odom_calibration/`（若设了 `XDG_DATA_HOME`，则使用其下同名目录）。需要将新采集写到项目内时，可从仓库根目录运行 `ros2 run fishbot_odom_calibration measure --data-dir "$PWD/data/local/odom_calibration"`。`bag_name` 对应该数据目录下的 `bags/` 子目录。删除条目后，原始 rosbag 仍可用于排查。CSV 可以单独复制到 Windows。

已有测量的 CSV、数据库和 rosbag 副本见[里程计标定归档](../../data/README.md#里程计标定)。

## MATLAB 读取

```matlab
T = readtable('fishbot_calibration.csv');
data = T{:, {'left_ticks', 'right_ticks', 'distance_m', 'angle_rad'}};
```

`left_ticks` 和 `right_ticks` 是前进为正的编码器计数差。`angle_deg` 保留输入的角度，`angle_rad` 是换算后的弧度。已有试次可用[最小二乘脚本](../../data/odometry/analysis/fit_odometry_ols.m)重算有效轮距，并与[归档拟合图](../../data/odometry/figures/odometry_calibration_fit_and_residuals.png)对照。
