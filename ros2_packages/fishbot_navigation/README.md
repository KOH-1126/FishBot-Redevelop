# fishbot_navigation

FishBot 的 ROS 2 Humble 静态地图导航包。Map Server 发布地图，AMCL 根据雷达和里程计定位，Smac 2D A* 规划全局路径，Regulated Pure Pursuit 跟踪路径。

## 启动与检查

在仓库根目录操作。按根目录 `README.md` 的「首次准备」一节安装导航依赖、构建 micro-ROS Agent 并准备板端固件。

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --symlink-install
./scripts/start_host.sh --nav --check
./scripts/start_host.sh --nav
```

默认使用 [Metis 地图](../../maps/metis/fishbot_map.yaml)。在 TR 走廊使用下列命令，其他场地可传入对应地图的 YAML。

```bash
./scripts/start_host.sh --nav --map maps/TRcorridor/fishbot_map.yaml
```

导航模式会关闭键盘遥控，与 SLAM 模式互斥。已有 Agent 时可加 `--without agent`。无图形界面时可加 `--without rviz`，模型 TF 仍会发布。

在 RViz 用 **2D Pose Estimate** 标出实车位置和车头方向。等待导航变为 **active**，确认雷达点与地图墙线对齐，再用 **Nav2 Goal** 下发目标。可另开一个终端检查定位 TF、导航状态和速度发布者。

```bash
source /opt/ros/humble/setup.bash
ros2 lifecycle get /bt_navigator
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic info -v /cmd_vel
```

## 接口与配置

| 接口 | 来源或用途 |
| --- | --- |
| `/scan` | [m1c1_lidar](../m1c1_lidar/README.md) 发布，供 AMCL、代价地图和近障检查使用。 |
| `/scan/gap_clearing` | 雷达驱动发布的补充清障扫描，供全局和局部代价地图清除窄间隙中的残留栅格。 |
| `/odom` 与 `odom → base_footprint` | [主控](../../ESP-firmware/MainProject/README.md)发布消息，[fishbot_odometry](../fishbot_odometry/README.md)广播 TF。 |
| `base_footprint → laser_link` | [模型包](../fishbot_description/README.md)经 URDF 和 `robot_state_publisher` 提供。 |
| `map → odom` | AMCL 在初始化位姿后发布。 |
| `/cmd_vel` | 导航速度依次通过速度平滑、近障检查和超时守护，再以 `geometry_msgs/msg/Twist` 发送至主控。 |

- [nav2.yaml](config/nav2.yaml)集中配置 AMCL、代价地图、规划器、控制器与超时。全局栅格为 0.05 m，局部滚动栅格为 0.025 m，分别采用圆形和底盘多边形轮廓。
- [navigation.launch.py](launch/navigation.launch.py)启动定位和导航组件。已有完整硬件 ROS 图时，可加载 `install/setup.bash` 后单独执行以下命令。

```bash
ros2 launch fishbot_navigation navigation.launch.py map:="$PWD/maps/metis/fishbot_map.yaml"
```

- [行为树](behavior_trees/)定义单目标和多目标任务。启动脚本加载包内的 [RViz 布局](rviz/navigation.rviz)。
- 运行日志见根目录的 `data/local/host/`，[代价地图诊断归档](../../data/README.md#导航诊断)提供原始快照及图表。
