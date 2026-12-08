# OdometryCalibration 编码器标定固件

用于采集左右轮编码器计数，配合上位机记录实测距离和车身转角。固件通过相对符号链接复用 [MainProject](../MainProject/README.md) 的车体配置和控制库。标定版的 `WheelControl` 与 `MicroRos` 在本工程维护。

## 构建与烧录

从仓库根目录执行。将示例中的 `/dev/ttyUSB0` 替换为实际主控串口。

```bash
pio run -d ESP-firmware/OdometryCalibration -e calibration
pio run -d ESP-firmware/OdometryCalibration -e calibration -t upload --upload-port /dev/ttyUSB0
```

默认沿用 `MainProject/include/WifiSecrets.hpp`。需要专用配置时，可在本工程的 `include/` 中放置 `WifiSecrets.hpp`。上位机使用根目录的 [Agent 启动脚本](../../scripts/run_agent.sh)。

## 话题与采集

`/wheel_ticks` 使用 `std_msgs/msg/Int64MultiArray`，以约 20 Hz 发布，QoS 为 Best Effort。`data` 的四个元素依次是本次上电的随机标识、主控单调采样时间（µs）、左轮累计 ticks 和右轮累计 ticks。两轮均以向前滚动为正。计数从上电开始，Wi-Fi 重连时延续。

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /wheel_ticks --once --qos-reliability best_effort
```

启动 [fishbot_odom_calibration](../../ros2_packages/fishbot_odom_calibration/README.md) 记录试次并导出 CSV。[里程计标定归档](../../data/README.md#里程计标定)包含历史 CSV、原始 ROS bag 和拟合残差。
