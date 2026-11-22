# m1c1_lidar

上位机 ROS 2 Humble Python 功能包。接收 ESP8266 MiniV1 雷达的 UDP 分片，
完成校验、组包和时间同步，默认发布 `/scan`（`sensor_msgs/msg/LaserScan`）与 `/lidar/status`。
默认监听 UDP 8889，不经过 micro-ROS Agent。

在 MyProject 根目录构建和运行：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --packages-select m1c1_lidar --symlink-install
source install/setup.bash
ros2 run m1c1_lidar m1c1_lidar
# 热点屏蔽广播时可指定雷达 IP：
ros2 run m1c1_lidar m1c1_lidar --ros-args -p device_ip:=10.58.106.27
```

也可通过 `ESP-firmware/Laser_Firmware/tools/run_lidar.sh` 直接运行源码，无需提前构建。
同一端口一次只能运行一个接收端。

默认 frame 为 `laser_link`，与 `fishbot_description` 模型一致，无需额外指定 `frame_id` 参数。
`laser_link` 的 +X 朝车尾偏车左 12°、+Z 朝下，URDF 固定关节为 `rpy=(π, 0, 168°)`。
驱动在发布前反向排列固件的角度格，保留零格，`angle_increment` 仍绕局部 +Z 正向递增。
固件角度符号修正与该 TF 配套使用，无需重刷固件；不要再在固件中叠加安装角度。
在 RViz 中使用 `base_footprint` 或连通 TF 后的 `odom` 作为 Fixed Frame 查看相对车体的扫描。
若使用 `laser_link` 作为 Fixed Frame，视角也会跟随向下的雷达坐标轴。订阅 `/scan` 使用 Best Effort。

固件、协议说明与端到端测试见 [`../../ESP-firmware/Laser_Firmware`](../../ESP-firmware/Laser_Firmware)。
