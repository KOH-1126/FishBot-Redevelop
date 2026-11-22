# MyProject

小车固件与上位机 ROS 2 功能包分开管理：

```text
ESP-firmware/                     烧录到板端的 PlatformIO 工程
  MainProject/                    ESP32 主控：电机、里程计、micro-ROS
  Laser_Firmware/                 ESP8266 雷达固件
  Experiment-MotorControl/         电机调参实验与已归档结果
  Experiment-microros/             micro-ROS 通信实验
ros2_packages/                    上位机 ROS 2 功能包
  fishbot_description/             URDF、网格、RViz 与展示启动文件
  fishbot_odometry/                订阅里程计，广播 odom → base_footprint 动态 TF
  m1c1_lidar/                     雷达 UDP 接收与 LaserScan 发布
references/                       硬件资料与笔记
scripts/                          一键启动、Agent、键盘、里程计检查与主控构建/测试脚本
```

`ESP-firmware/COLCON_IGNORE` 阻止 colcon 递归扫描固件及其下载依赖。
主控相关脚本统一位于根目录 `scripts/`；Agent 默认构建到根目录 `.agent_ws/`。
实验工程自己的独立脚本仍保留在实验目录中。

## 构建上位机功能包

在本目录执行，使用系统 Python 对应的 ROS 2 Humble 环境：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --symlink-install
source install/setup.bash
ros2 run m1c1_lidar m1c1_lidar
# Agent 和主控已运行时，另一个终端启动里程计 TF：
ros2 launch fishbot_odometry odom_tf.launch.py
# 另一个终端可启动模型展示：
ros2 launch fishbot_description display.launch.py
```

查看实车运动时将 RViz 的 Fixed Frame 设为 `odom`。
`fishbot_odometry` 沿用固件上电原点和消息时间戳；启动电脑节点不会重新清零里程计。
详见 [fishbot_odometry](ros2_packages/fishbot_odometry/README.md)。

## 构建板端固件

进入目标 PlatformIO 工程目录后构建，例如主控：

```bash
cd ESP-firmware/MainProject
~/.platformio/penv/bin/pio run
```

雷达固件在 `ESP-firmware/Laser_Firmware` 构建。烧录、Agent 构建与运行命令见各工程 README。
主控 Agent 在 MyProject 根目录先执行 `./scripts/build_agent.sh`，再执行 `./scripts/run_agent.sh`。
本地 `WifiSecrets.hpp` 和 `UpdateSecrets.hpp` 保留且由 Git 忽略；新环境使用同目录的 example 文件配置。

## 主控电脑端脚本

### 一键启动上位机

完成上位机功能包和 Agent 的首次构建后，在一个终端执行：

```bash
./scripts/start_host.sh
```

默认启动 micro-ROS Agent、雷达 UDP 接收、里程计 TF、RViz 和键盘控制。
Agent 入口同时提供 UDP 8890 自动发现服务，主控使用支持发现的新固件后，热点网段或电脑 IP 变化无需重新烧录。
发现依赖同一局域网允许广播和回复；受限时仍可使用主控配置中的备用 Agent IP。
脚本自动加载 ROS 2 Humble 与本工程环境，可从任意目录通过绝对路径运行。
RViz 复用现有 `display.launch.py`，同时启动模型和关节状态发布器，加载 `overall.rviz`；
查看实车运动时，将 RViz 的 Fixed Frame 改为 `odom`。

**选择组件：** 编辑 `scripts/start_host.sh` 顶部的「用户配置区」，在 `COMPONENTS` 中
注释对应行即可禁用，取消注释即可恢复。该区域还可配置 Agent/雷达端口、雷达 IP 和启动参数。
临时跳过组件、预览命令或仅检查依赖：

```bash
./scripts/start_host.sh --without rviz                    # 本次不开 RViz
./scripts/start_host.sh --without agent                   # 复用已经运行的 Agent
./scripts/start_host.sh --without rviz --without keyboard # 无桌面/无交互终端
./scripts/start_host.sh --dry-run                         # 只显示命令
./scripts/start_host.sh --check                           # 检查环境和端口，不启动
```

键盘控制直接使用当前终端，速度和按键沿用 `run_keyboard.sh`：`i` 前进、`,` 后退、
`j/l` 转向、`k` 或空格停车。其他组件分别写入 `log/host/<启动时间>-<随机后缀>/<组件>.log`，
可在需要时用 `tail -f` 查看。按 **Ctrl-C** 统一关闭本次启动的全部组件；任一组件退出，
脚本也会自动关闭其余组件并提示日志位置。启动前会检查依赖和 UDP 端口占用，
同一工程的该脚本不能重复运行。主控和雷达应使用现有固件的网络配置，并与电脑网络互通。

### 单独运行与检查

在 MyProject 根目录执行：

```bash
./scripts/build_agent.sh           # 首次构建 micro-ROS Agent
./scripts/run_agent.sh             # 启动 Agent，默认 UDP 8888
# 另一个终端：
./scripts/run_keyboard.sh          # 键盘控制
# 只读检查里程计：
source /opt/ros/humble/setup.bash
python3 scripts/check_odometry.py
# 固件构建过一次、生成消息头后：
./scripts/test_native.sh
```

这些入口支持从其他目录通过绝对路径运行。`test_native.sh` 自动定位主控固件源码；
`microros_flags.py` 由主控 `platformio.ini` 的 `extra_scripts` 自动加载，不单独运行。

## 清理约定

`.pio/`、`.agent_ws/`、`build/`、`install/`、`log/`、Python 缓存和 PlatformIO 生成的编辑器索引可重新生成，不提交。
`Experiment-MotorControl/data/2026-11-15` 是已归档实验依据，保留其中的原始数据、参数与图表。
2026-11-20 整理时，临时采集、运行结果及原板 Flash 备份已移到工程旁的
`../MyProject-cleanup-backup-2026-11-20/`，保留原相对目录。旧验收文档中的对应记录路径以该备份为准。
同日集成启动入口时，清除了旧 colcon/Agent 日志、Python 测试缓存及主控 `.pio/build/`
编译临时产物，释放约 44 MiB；保留上位机与 Agent 的可运行安装结果、固件下载依赖和本次启动验证日志。

雷达协议和端到端联调测试仍位于 `ESP-firmware/Laser_Firmware/test/native`，
通过 `ESP-firmware/Laser_Firmware/tools/check.sh` 执行，会使用 `ros2_packages/m1c1_lidar` 中的驱动。
