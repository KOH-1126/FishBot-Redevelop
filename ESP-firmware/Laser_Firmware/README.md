# MiniV1 雷达固件

面向已确认的 MiniV1：ESP-12F 解析串口、校验、角度修正和整圈整理，
通过手机热点 UDP 发送，上位机发布 `sensor_msgs/msg/LaserScan` 到 `/scan`。
本工程独立实现，不依赖 `RealBot_test`。

## 目录

- `src/main.cpp`：MiniV1 启动、串口、Wi-Fi、UDP 和 OTA。
- `include/LidarCore.hpp`：两字节采样解析、角度修正、分圈和传输编码。
- `include/LidarConfig.hpp`：波特率、角度格数、范围、接收地址和超时配置。
- [`../../ros2_packages/m1c1_lidar`](../../ros2_packages/m1c1_lidar)：独立 ROS 2 包，负责组包、时间同步与发布。
- `tools`：启动、OTA、检查和实机测量工具。
- `test/native`：串口实录回归、传输测试和 ROS 集成测试。
- `backups`：原固件备份约定位置；`data`：实机验收输出位置。两者均被 git 忽略。
  2026-11-20 清理时，`data` 旧结果已移到工程外备份，工程内未找到 `backups` 原固件文件。

## 硬件与通信

- MiniV1：115200 baud /8N1，每点 2 字节，距离原值 /4 为毫米。
- UART0：ESP8266 GPIO3 RX 接雷达 TX，GPIO1 TX 接雷达 RX。
- GPIO4/5 保持输入。MiniV1 通过 UART 控制启动，不输出外部电机 PWM。
- SWURX、SWUTX 两组跳线：5–6 为 Wifi↔USB 烧录；1–2 为 Lidar↔Wifi 运行。
- EN 接通，雷达与转接板正常供电。转接板原理图在项目 `references` 目录。
- 手机热点配置在忽略的 `include/WifiSecrets.hpp`，板端使用 DHCP。
  最近实机地址为 `10.58.106.27`，主机为 `10.58.106.75`；地址可能随热点变化。
- UDP 端口 8889。主机支持自动发现、订阅和显式指定雷达 IP。
  回退主机地址在 `LidarConfig.hpp` 中，广播被热点阻断时可显式指定雷达 IP。

已验证的启动序列保留为：查询版本 `AA55 FC03`，启动 `AA55 F00F`，
收到启动应答后等待 5 秒，再发送低速/低曝光 `AA55 F10E`。
无数据时每 15 秒重试；稳定数据流中断 5 秒后重新初始化串口和启动流程。

## 状态灯

状态灯使用 GPIO2（[原厂定义](https://github.com/fishros/fishbot-laser-control/blob/main/components/led/led.c)），
按低电平点亮配置。采用非阻塞定时，不通过 delay 打断串口处理。

| 灯效 | 含义 |
|---|---|
| 每秒亮 100 ms | 尚未连接 Wi-Fi |
| 每成功发送一整圈短亮 20 ms | 所有扫描分片均被板端 UDP 发送接口接受 |
| 连接 Wi-Fi 后熄灭 | 当前没有扫描成功发送 |

只发送状态包或时钟包不会触发数据闪烁。UDP 无到达确认，因此闪灯不能证明上位机已收到、
已发布 `/scan` 或 micro-ROS Agent 在线。LED 引脚、电平和脉宽在 `LidarConfig.hpp` 中配置。

## 与主控板的通信区别

两块板连接同一手机热点，但使用不同的协议、端口和上位机接收程序：

| 板端 | 上位机接收程序 | ROS 2 接口 |
|---|---|---|
| 主控 ESP32：micro-ROS，经 Wi-Fi UDP8888 | micro-ROS Agent | 发布 `/odom`，接收 `/cmd_vel` |
| 雷达 ESP8266：自定义压缩数据，经 Wi-Fi UDP8889 | 本工程 `m1c1_lidar` 驱动 | 发布 `/scan`（LaserScan） |

雷达链路不经过 micro-ROS Agent。ESP8266 完成串口校验、角度修正、整圈整理和压缩；
上位机驱动完成 UDP 组包、时间映射并发布 ROS 2 消息。

## 运行

直接启动，无需先安装 ROS 包：

```bash
cd /home/jiaqingyang/ros2_ws/MyProject/ESP-firmware/Laser_Firmware
./tools/run_lidar.sh
# 也可显式指定地址：
./tools/run_lidar.sh --ros-args -p device_ip:=10.58.106.27
```

标准 ROS 包安装方式：

```bash
cd /home/jiaqingyang/ros2_ws/MyProject
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2_packages --packages-select m1c1_lidar --symlink-install
source install/setup.bash
ros2 run m1c1_lidar m1c1_lidar
```

一次只运行一个 UDP 接收端。首次连接和机械稳定可能需要十余秒。

```bash
ros2 topic hz /scan
ros2 topic echo /lidar/status --once --full-length
```

驱动默认使用与模型一致的 `laser_link`。RViz 的 Fixed Frame 可先设为 `laser_link`，
添加 `/scan`，Reliability 设为 Best Effort。
驱动使用 SensorDataQoS；未测量安装位姿，不发布底盘到雷达的 TF。

## 扫描与传输

- 720 格、0.5°，距离范围默认 0.1–6.0 m。固件传输角度已对厂家原始角度取负；
  上位机发布前反向排列角度格，匹配 `laser_link` 向下的 +Z 与朝车尾偏车左 12° 的 +X。
  ROS 消息角度仍按绕局部 +Z 的右手方向递增，安装姿态由 URDF 表达。
- 每个点独立做角度修正；同格保留较近返回，无返回的格为 `+inf`，不插值补点。
- 支持实机圈尾和圈标记略超过 360° 的角度，校验后归一化。
- MiniV1 不提供强度，LaserScan 的 `intensities` 始终为空。
- 默认有效性位图压缩，仅传真实返回的整数毫米距离；可通过 `kSparse=false` 关闭压缩。
- 每包不超过 1200 字节，密集扫描自动分片；只发布 CRC 正确且分片齐全的圈。
- `scan_time` 来自圈标记实测周期，时间戳为零度附近射线的估计采集时间。
  软件时钟同步存在串口缓存和无线链路误差；`time_increment=0`，不提供精确逐点运动补偿。

协议字段见 [PROTOCOL.md](PROTOCOL.md)，实机结果见 [VALIDATION.md](VALIDATION.md)。
`/lidar/status` 保留接收包、错误、溢出、丢圈、发送失败、启动阶段和时钟 RTT 等统计。

## 构建与烧录（默认 USB）

本机热点和 OTA 口令已配置并被 git 忽略。新环境分别复制
`WifiSecrets.example.hpp`、`UpdateSecrets.example.hpp`，填写热点和独立随机 OTA 口令。
不要提交本地口令或原固件备份。

```bash
~/.platformio/penv/bin/pio run
# USB 接入且两组跳线处于 5–6：
~/.platformio/penv/bin/pio run -t upload
# 后续可保持运行接线，经同一热点更新：
python3 tools/upload_ota.py --device-ip 10.58.106.27
```

USB 烧录后把两组跳线切回 1–2。OTA 更新及重启会短暂中断扫描。

## 检查与回退

```bash
./tools/check.sh
# 以下实机工具会占用 UDP8889，先停止普通驱动：
source /opt/ros/humble/setup.bash
mkdir -p data
python3 tools/verify_ros.py --seconds 30 --warmup 15 --output data/ros_verified.json
# 或仅测 UDP，不启动 ROS：
python3 tools/inspect_udp.py --seconds 20 --device-ip 10.58.106.27
```

历史备份文件名为 `backups/original-esp8266-24d7ebf7cb72.bin`，同目录 JSON 记录 SHA256。
本次目录迁移前该文件已不在工程内。需要回退时，先找到并核对原备份，
将其放回上述位置，再把两组跳线切到 5–6 后执行：

```bash
~/.platformio/penv/bin/python ~/.platformio/packages/tool-esptoolpy/esptool.py \
  --chip esp8266 --port /dev/ttyUSB0 --baud 460800 \
  write_flash 0x0 backups/original-esp8266-24d7ebf7cb72.bin
```

`.pio`、`build`、`install`、`log` 和 Python 缓存均为可重新生成的产物，不属于源码。
