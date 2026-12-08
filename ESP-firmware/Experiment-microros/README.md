# ESP32 ↔ Ubuntu micro-ROS Wi-Fi 实验

ESP32 Client 使用 **2.4 GHz Wi-Fi / UDP** 连接 Ubuntu 上的 Humble Agent。USB 用于烧录、可选串口日志或供电。
该实验验证心跳、回显和断线重连。正式底盘控制与里程计见 [MainProject](../MainProject/README.md)。

## 构建与烧录

| 项目 | 当前配置 |
| --- | --- |
| Ubuntu | 22.04 / ROS 2 Humble |
| ESP32 | ESP32 Dev Module，PlatformIO `fishbot` |
| 平台 | Espressif32 6.12.0 / Arduino 2.0.17 |
| 传输 | Wi-Fi UDP4，Agent 默认监听 UDP 8888 |
| Domain ID | 0，两端保持一致 |
| ESP32 节点 | `/microros/esp32_client` |
| Agent 安装位置 | 本目录 `.agent_ws/`，无需 Docker |

在本实验目录操作。通过 [Wi-Fi 模板](include/WifiSecrets.example.hpp)创建本机配置。

```bash
cp include/WifiSecrets.example.hpp include/WifiSecrets.hpp
```

填写 `WIFI_STA_SSID`、`WIFI_STA_PASSWORD`、`MICRO_ROS_AGENT_IP` 和 `MICRO_ROS_AGENT_PORT`。
Agent IP 是 Ubuntu 的 Wi-Fi IPv4 地址；`ip -4 addr` 可查看。电脑和 ESP32 连接同一个
2.4 GHz 热点，并允许设备互访。Ubuntu 的 DHCP 地址变化后，需要修改 Agent IP 并重新烧录；
可通过 DHCP 地址保留固定电脑地址。本机配置由 Git 忽略。

首次运行时构建本实验的 Agent。脚本将固定的 Humble 源码构建到本目录的 `.agent_ws/`。依赖包括 Git、CMake、编译器、colcon、Humble 开发环境和 spdlog 开发库。

```bash
./scripts/build_agent.sh
~/.platformio/penv/bin/pio run -e fishbot
~/.platformio/penv/bin/pio run -e fishbot -t upload
```

烧录前关闭串口监视器。UDP Agent 不占用串口，可以保持运行。
传输方式、micro-ROS 内存或消息配置变化后，先执行
`~/.platformio/penv/bin/pio run -e fishbot -t clean_microros`，再重新编译。
仅修改本地 SSID、密码、IP 或端口时重新编译和烧录即可。

本实验固定 Espressif32 6.12.0：平台 8.0.0 的参数格式与该版本 micro-ROS 构建脚本不兼容。
`.vscode/settings.json` 关闭自动索引重建，避免首次构建与 IDE 同时拉取 micro-ROS 依赖；
构建完成后可以手动运行 “PlatformIO: Rebuild IntelliSense Index”。
本实验默认使用 ROS Domain ID 0，修改时需同步调整板端、Agent 脚本的校验及主机环境。

## 启动与检查

在第一个终端启动 Agent。

```bash
./scripts/run_agent.sh
```

此脚本启动 `micro_ros_agent udp4 --port 8888`，无需 ESP32 串口连接。
按 Ctrl+C 停止。更换端口例如 `./scripts/run_agent.sh 9999`，必须同步修改板端端口并重新烧录。

另开一个终端检查 ROS 话题。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
python3 scripts/smoke_test.py
ros2 node list
ros2 topic echo /microros/heartbeat --qos-reliability best_effort
```

`smoke_test.py` 自动验证至少 5 个递增心跳和本轮整数回显，失败时返回非零退出码。
持续观察可用 `python3 scripts/smoke_test.py --duration 30 --timeout 40`。
手动测试可先运行 `ros2 topic echo /microros/echo`，在另一终端发送：

```bash
ros2 topic pub --once /microros/command std_msgs/msg/Int32 '{data: 42}'
```

| Topic | 类型 | 方向 | 行为 / QoS |
| --- | --- | --- | --- |
| `/microros/heartbeat` | `std_msgs/msg/Int32` | ESP32 → Ubuntu | 2 Hz 自增计数，best effort |
| `/microros/command` | `std_msgs/msg/Int32` | Ubuntu → ESP32 | reliable，收到整数后原样回显 |
| `/microros/echo` | `std_msgs/msg/Int32` | ESP32 → Ubuntu | reliable，回传 command 的值 |

Client 等待连接时每 500 ms 探测 Agent，已连接时每秒探测一次，单次超时 250 ms，
连续三次失败才释放 ROS 实体并重连，避免热点延迟导致误判。Wi-Fi 断开时等待网络恢复，
并每 10 秒重试连接。启动时热点不可用也不会永久阻塞在 Wi-Fi 初始化。
Agent 重连保留心跳计数；ESP32 复位则从 0 开始。

## 脱离电脑 USB 运行

完成烧录后，用板子支持的电池或其他独立电源给 ESP32 供电，再拔掉与电脑的 USB 数据线。
保持热点和 Ubuntu Agent 运行，重新执行 smoke test 即可检查无线通信。
仅拔掉唯一供电线会让 ESP32 关机，必须先保证供电。
Wi-Fi 版可同时使用串口日志与 ROS 通信，日志波特率为 115200。

## 排障

- 串口日志能看到 ESP32 IP、Agent 地址、连接和断线状态，不输出密码。
- ESP32 连不上热点时，检查 2.4 GHz、凭据及热点设备数量限制。
- Wi-Fi 已连但 Agent 不通时，检查电脑 IP、UDP 端口、防火墙及热点的客户端隔离设置。
- `ss -lunp 'sport = :8888'` 可检查 Agent 是否监听；`ip -4 addr` 查看电脑地址。
- 心跳为 best effort，`ros2 topic echo` 要指定对应 QoS。
- ROS 图显示旧节点时，检查 domain，再用 `ros2 daemon stop` / `ros2 daemon start` 刷新。
- Agent 重启测试：Ctrl+C 停止，等待 5 秒，再启动并运行 smoke test，无需复位 ESP32。

## 验证与历史备份

[Wi-Fi 实验验收](VALIDATION.md)和[串口基线](VALIDATION-serial.md)保留了当时的测试记录。原实验记录曾放在工程外的 `MyProject-cleanup-backup-2026-11-20`。其中 `esp32-before-microros.bin` 是含分区和 NVS 的整片 Flash 备份，需按原板和随附校验记录核验。现有固件归档目录见[本机运行记录](../../data/README.md#本机运行记录)。

- [官方 PlatformIO Wi-Fi 传输与 UDP Agent 配置](https://github.com/micro-ROS/micro_ros_platformio)
- [官方 Humble Agent 源码](https://github.com/micro-ROS/micro-ROS-Agent/tree/humble)
- [官方重连示例](https://github.com/micro-ROS/micro_ros_arduino/blob/humble/examples/micro-ros_reconnection_example/micro-ros_reconnection_example.ino)
