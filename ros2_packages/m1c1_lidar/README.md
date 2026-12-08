# m1c1_lidar

上位机 ROS 2 Humble Python 功能包。接收 ESP8266 MiniV1 雷达的 UDP 分片，
完成校验、组包和时间同步，默认发布 `/scan`（`sensor_msgs/msg/LaserScan`）与 `/lidar/status`。
默认监听 UDP 8889，不经过 micro-ROS Agent。

## 构建与启动

从仓库根目录执行。

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --packages-select m1c1_lidar --symlink-install
source install/setup.bash
ros2 run m1c1_lidar m1c1_lidar
# 热点屏蔽广播时，替换下面的示例 IP 为雷达实际地址
ros2 run m1c1_lidar m1c1_lidar --ros-args -p device_ip:=192.168.1.50
```

也可通过[源码启动脚本](../../ESP-firmware/Laser_Firmware/tools/run_lidar.sh)直接运行。
同一端口一次只能运行一个接收端。

## 坐标系与话题

默认 frame 为 `laser_link`，与 [fishbot_description](../fishbot_description/README.md) 的 URDF 一致。
`laser_link` 的 +X 朝车尾偏车左 12°、+Z 朝下，URDF 固定关节为 `rpy=(π, 0, 168°)`。
驱动在发布前反向排列固件的角度格，保留零格，`angle_increment` 仍绕局部 +Z 正向递增。
固件角度符号修正与该 TF 配套使用，无需重刷固件；不要再在固件中叠加安装角度。
在 RViz 中使用 `base_footprint` 或连通 TF 后的 `odom` 作为 Fixed Frame 查看相对车体的扫描。
若使用 `laser_link` 作为 Fixed Frame，视角也会跟随向下的雷达坐标轴。订阅 `/scan` 使用 Best Effort。

Nav2 的全局与局部代价地图会订阅 `/scan/gap_clearing` 作为补充清障源。仅在窄角度间隙两侧都有距离相近的有效回波时才补充射线，射线长度止于较近回波之前。原始 `/scan` 继续用于障碍标记、定位和近距离防撞。

## 检查与相关资料

```bash
ros2 topic hz /scan
ros2 topic echo /lidar/status --once --full-length
```

[雷达固件](../../ESP-firmware/Laser_Firmware/README.md)提供烧录、协议和端到端验证入口。[导航配置](../fishbot_navigation/README.md#接口与配置)说明两个扫描话题分别用在何处。
