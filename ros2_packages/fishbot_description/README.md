# fishbot_description

依据 `references/fishbot.png` 和 `bot_me_1`、`bot_me_2`、`bot_me_3` 建立的简化 ROS 2 模型。
入口为 `urdf/fishbot.urdf`，不需要 Xacro 转换。长度单位为米，角度为弧度。

## 模型与坐标系

包含带前圆弧和车轮避让槽的底板、上层板、支柱、两侧电机和车轮、前部电池与主控板、前万向球轮、后部小电路板，以及顶部圆柱雷达。没有螺孔或电路板细节。
底板使用本包的简化二进制 STL，其余使用 URDF 基本几何体。RViz 不支持 ASCII STL，重新导出底板时须保持二进制格式，网格坐标单位为米。

车体坐标系采用 X 向前（主控板和圆弧端）、Y 向左、Z 向上；零轮角时轮子与车体方向一致。
`laser_link` 按雷达自身零位建立，方向见下文。
`base_link` 设在**估计质心**：轮轴中点前方 15 mm，离地 45 mm。真实质心需称重或测量后校准。
`base_footprint` 位于它的正下方地面处，以固定关节连接，适用于平地直立模型。

| 坐标系 | 父坐标系 | 平移 xyz（m） | 定义 |
| --- | --- | --- | --- |
| base_footprint | 无 | — | 模型根坐标系，贴地 |
| base_link | base_footprint | 0, 0, 0.045 | 估计质心 |
| left_wheel | base_link | -0.015, 0.087, -0.0125 | 左轮轴心 |
| right_wheel | base_link | -0.015, -0.087, -0.0125 | 右轮轴心 |
| laser_link | base_link | -0.024, 0, 0.06065 | 雷达圆柱轴线上的几何中心 |
| imu_link | base_link | 0.061, -0.006, 0.0046 | 红色标记的 IMU 在主控板上表面的投影位置 |

两个轮关节为 `continuous`，旋转轴均为局部 +Y；正转对应车辆向 +X 滚动。轮子 link 随轮角转动，圆柱几何体单独旋转 90° 对齐轮轴。
IMU 的小色块从安装表面向上延伸，坐标原点仍在板面，IMU 方向暂按车体对齐。

IMU 平面位置依据 `references/IMU.png` 的红色标记确定。该俯视图中车头朝下，
图像右方对应车体 +Y（向左），因此图像左侧的上层板边缘为 `y=-62 mm`。
标记点距这条边向图像右方 56 mm，得到 `y=-62+56=-6 mm`，即位于车体中心线右侧 6 mm。
上层板前缘到轮轴的距离按 `bot_me_1.png` 的 124 mm 板宽比例估计约为 39 mm，
结合轮轴在 `base_link` 后方 15 mm，板前缘为 `x=-15+39=24 mm`；
标记点再向前 37 mm，得到 `x=24+37=61 mm`。
这也与现有模型的上层板前缘（中心 -24 mm，加半长 48 mm）一致。
平面位置建议按约 ±2–3 mm 的估算误差理解，此范围不是实测精度。
高度沿用 `bot_me_3.png` 的主控板上表面：离地 `18+31.6=49.6 mm`，
相对 `base_link` 为 `z=49.6-45=4.6 mm`。
图中没有芯片内部敏感中心高度或轴向信息，因此原点仍取板面投影，`rpy=(0, 0, 0)` 仍为待实测确认的假设。

雷达姿态依据底盘安装图与 M1C1 Mini 零位示意图推定：`laser_link` 的 +X 指向车尾偏车左 12°，
+Z 朝下，+Y 按右手系确定。`laser_joint` 使用 `rpy=(π, 0, 168°)`，对应
`Rz(168°) * Rx(180°)`；原点仍为 `(-0.024, 0, 0.06065)` m，没有从俯视图推定新的安装高度。
在车体系下，雷达 +X 为 `(-0.978148, 0.207912, 0)`，+Y 为 `(0.207912, 0.978148, 0)`，+Z 为 `(0, 0, -1)`。

固件传输角度已对厂家原始角度取负；`m1c1_lidar` 在发布前将角度格反向排列（保留零格），
以匹配新的向下 +Z。姿态与驱动需配套更新，不能仅翻转 URDF 或重复增加 12° 偏置。
以上 12° 的左右方向按所给两图的安装对应关系推定，尚需用已知位于车前/车左的障碍物做实机确认。

## 尺寸依据与估计

**草图中的 70 mm 是安装孔距，不作为轮径依据。** 车轮参数沿用现有固件 `ESP-firmware/MainProject/include/RobotConfig.hpp`：半径 32.5 mm，轮距 174 mm。

| 参数 | 采用值 | 依据 |
| --- | --- | --- |
| 轮径 | 65 mm | 现有固件 |
| 轮距（轮中心间） | 174 mm | 现有固件 |
| 轮宽 | 27 mm | 根据草图比例估计 |
| 底板前圆弧半径 | 90 mm | 草图 R90 |
| 底板总宽 | 180 mm | 草图标注；轮槽区域收窄 |
| 上层板宽 | 124 mm | 草图标注 |
| 底板 / 上层板厚 | 3 mm / 3 mm | 侧视图与估计 |
| 底板下表面离地 | 18 mm | 估计 |
| 上层板上表面离地 | 52 mm | 根据侧视图估计 |
| 主控板上表面离地 | 49.6 mm | 底板下表面上方 31.6 mm |
| 雷达顶面离地 | 113.65 mm | 底板下表面上方 95.65 mm |
| 雷达直径 / 高度 | 60 mm / 16 mm | 根据草图比例估计 |
| 主控板长 / 宽 | 58 mm / 85 mm | 根据俯视图比例估计 |

其他位置、质量和惯量均为近似值。`base_link` 的惯量代表简化车体，轮子、雷达和 IMU 各有估计惯量；这些不是经过辨识的动力学参数。
碰撞模型使用简化几何体，其中底板的碰撞盒近似圆弧外形。未配置驱动插件或 ros2_control。

## 构建与查看

```bash
cd /home/jiaqingyang/ros2_ws/MyProject
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --packages-select fishbot_description --symlink-install
source install/setup.bash
ros2 launch fishbot_description display.launch.py
```

上面的 `--base-paths` 限定本包，避免工作空间内教程中的同名包发生冲突。

RViz 默认加载本包的 `rviz/overall.rviz`（从 `/home/jiaqingyang/ros2_ws/overall.rviz` 复制），
包含小车模型、TF、`/odom` 和 `/scan`，雷达订阅使用 Best Effort。
如需调整启动默认布局，请保存到包内这份配置并重新构建；包外的原文件独立保留。
配置的 Fixed Frame 为 `base_footprint`；实车运行时另启
`ros2 launch fishbot_odometry odom_tf.launch.py` 连通 `odom -> base_footprint`，
并将 RViz 的 Fixed Frame 改为 `odom`，即可查看车体运动与里程计轨迹。

底板为青绿色，上层板为深蓝色，轮毂和电池为金橙色，雷达为浅灰色。启动时默认使用后台关节状态发布器，让活动的轮子坐标系持续显示。需要转动车轮时，运行 `ros2 launch fishbot_description display.launch.py gui:=true` 打开关节滑块窗口；这个窗口关闭后车轮的动态 TF 会停止发布。无需图形界面时：

```bash
ros2 launch fishbot_description display.launch.py gui:=false rviz:=false
```

此启动文件用于独立展示，会发布演示用 `/joint_states`。接入实车时应由真实编码器节点提供轮关节状态，并运行 `robot_state_publisher`。
里程计节点应发布 `odom -> base_footprint`，避免同时为 `base_link` 设置另一个父坐标系。
