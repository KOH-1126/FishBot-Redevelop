# fishbot_odometry

订阅[主控固件](../../ESP-firmware/MainProject/README.md)发布的 `/odom`（`nav_msgs/msg/Odometry`），用消息中的位姿和采样时间广播动态 TF。

```text
odom                      本包发布动态 TF
└── base_footprint         robot_state_publisher 按 URDF 发布后续 TF
    └── base_link
        ├── left_wheel
        ├── right_wheel
        ├── laser_link
        └── imu_link
```

## 原点与时间戳

主控上电时以当前车体位置为 `odom` 原点、初始朝向为 `odom` 的 +X。运动后 `odom` 原点保持在原处，`base_footprint` 随车移动。
现有固件实际按轮轴中点积分，而 URDF 的 `base_footprint` 在轮轴前方 15 mm，
当前沿用这一近似；严格匹配时应在里程计源端统一修正位姿与速度的参考点，
不能只给 TF 加偏置而让 `/odom` 保持原值。本包没有修改固件的积分逻辑。

**启动本节点不会清零里程计。** 如果固件已运行并产生位移，第一帧 TF 使用收到的实际位姿；
不能只把 TF 归零而保留原 `/odom`，否则二者会矛盾。要建立新的上电原点，需在停车后重启主控。
主控重启会让位姿归零，运行中的导航/建图需要一并重新初始化。

TF 原样使用消息的采样时间戳，不以电脑接收时间替代。不在收到首帧前发布假零位，
数据停止后也不以当前时间重发旧位姿。电脑端默认 `use_sim_time=false`，与固件的 Agent 校时一致。
零/非法/重复/倒退时间戳、错误 frame、非有限位姿和非单位四元数被拒绝并限频告警。
回放 rosbag 时可设置 `use_sim_time:=true`；循环回放或将时钟向后跳转后需重启本节点。

## 构建与启动

在 MyProject 根目录：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --packages-select fishbot_odometry --symlink-install
source install/setup.bash
ros2 launch fishbot_odometry odom_tf.launch.py
```

Agent 与主控需正常运行才能收到 `/odom`。也可直接启动节点：

```bash
ros2 run fishbot_odometry odom_tf
```

为查看模型和扫描，可在另一终端启动 [fishbot_description](../fishbot_description/README.md)。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_description display.launch.py
```

在 RViz 使用默认的 `odom` Fixed Frame 观察小车轨迹。整车联调可通过 [上位机启动脚本](../../scripts/start_host.sh)一并启动 Agent、里程计 TF 和模型。

检查动态 TF：

```bash
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 topic hz /tf
```

启动参数 `odom_topic`、`odom_frame`、`base_frame` 默认分别为 `/odom`、`odom`、`base_footprint`。
自定义 frame 必须与输入消息一致；参数不用于强制改写消息坐标系。
订阅采用 Best Effort / Volatile、队列深度 5，兼容当前 Reliable 固件和 Best Effort 数据源。
TF 频率跟随输入，当前固件目标为 20 Hz。

`odom -> base_footprint` 只能由一个节点广播。本包单独启动即可，
不要同时运行同边的静态 TF 或启用 EKF 的 `publish_tf`；以后接入 `robot_localization`
时停止本节点，交由融合节点广播。`map -> odom` 由后续 SLAM/定位负责。

## 测试

```bash
source /opt/ros/humble/setup.bash
colcon test --base-paths ros2_packages --packages-select fishbot_odometry --event-handlers console_direct+
colcon test-result --test-result-base build/fishbot_odometry --verbose
```

测试在独立 ROS domain 中用合成消息验证真实 DDS `/odom -> /tf` 通路，不连接电机。
