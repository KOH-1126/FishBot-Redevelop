# Laser_Firmware 雷达固件

ESP8266（ESP-12F）解析 MiniV1 串口数据，完成校验、角度修正和分圈，再经 UDP 8889 发送给 [m1c1_lidar](../../ros2_packages/m1c1_lidar/README.md)。上位机组包、换算时间并发布 `/scan`。雷达链路直接连接驱动，ESP32 主控则通过 micro-ROS Agent 通信。

## 硬件与通信

- MiniV1：115200 baud /8N1，每点 2 字节，距离原值 /4 为毫米。
- UART0：ESP8266 GPIO3 RX 接雷达 TX，GPIO1 TX 接雷达 RX。
- GPIO4/5 保持输入。MiniV1 通过 UART 控制启动，不输出外部电机 PWM。
- SWURX、SWUTX 两组跳线：5–6 为 Wifi↔USB 烧录；1–2 为 Lidar↔Wifi 运行。
- EN 接通，雷达与转接板正常供电。见[转接板资料](<../../references/ESP-12F 雷达.png>)。
- 手机热点配置在忽略的 `include/WifiSecrets.hpp`，板端使用 DHCP。
- UDP 端口 8889。主机支持自动发现、订阅和显式指定雷达 IP。
  回退主机地址在 `LidarConfig.hpp` 中，广播被热点阻断时可显式指定雷达 IP。

已验证的启动序列保留为：查询版本 `AA55 FC03`，启动 `AA55 F00F`，
收到启动应答后等待 5 秒，再发送低速/低曝光 `AA55 F10E`。
无数据时每 15 秒重试；稳定数据流中断 5 秒后重新初始化串口和启动流程。

## 构建与烧录

从仓库根目录进入 `ESP-firmware/Laser_Firmware`。按 [Wi-Fi 模板](include/WifiSecrets.example.hpp)和 [OTA 模板](include/UpdateSecrets.example.hpp)创建本机的 `WifiSecrets.hpp` 与 `UpdateSecrets.hpp`，填写热点和独立 OTA 口令。

```bash
~/.platformio/penv/bin/pio run
# USB 接入且两组跳线处于 5–6：
~/.platformio/penv/bin/pio run -t upload
# 经同一热点 OTA 更新时，替换为雷达实际 IP
python3 tools/upload_ota.py --device-ip 192.168.1.50
```

USB 烧录后把两组跳线切回 1–2。OTA 更新及重启会短暂中断扫描。

## 上位机联调

在本固件目录可直接从源码启动驱动。ROS 功能包的安装方式见 [m1c1_lidar](../../ros2_packages/m1c1_lidar/README.md)。

```bash
./tools/run_lidar.sh
# 将示例地址换成雷达在当前热点的 IP
./tools/run_lidar.sh --ros-args -p device_ip:=192.168.1.50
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
- `scan_time` 来自圈标记实测周期。整圈时间戳固定使用本圈起始标记的估计采集时间，
  避免回波变化导致参考时间在圈头和圈尾之间切换。上位机把该时间映射为 ROS 时间。
  串口缓存和无线链路仍会引入估计误差；`time_increment=0`，表示无逐点采集时间。

协议字段见 [PROTOCOL.md](PROTOCOL.md)，实机结果见 [VALIDATION.md](VALIDATION.md)。
`/lidar/status` 保留接收包、错误、溢出、丢圈、发送失败、启动阶段和时钟 RTT 等统计。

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

## 检查与回退

```bash
./tools/check.sh
# 以下实机工具会占用 UDP8889，先停止普通驱动：
source /opt/ros/humble/setup.bash
python3 tools/verify_ros.py --seconds 30 --warmup 15 --output ../../data/local/lidar/ros_verified.json
# 仅测 UDP 时，替换为雷达实际 IP
python3 tools/inspect_udp.py --seconds 20 --device-ip 192.168.1.50
```

原 ESP8266 Flash 的历史备份名为 `original-esp8266-24d7ebf7cb72.bin`。该文件在归档前已缺失。持有本机副本时，先按随附记录核对 SHA-256 和板卡，再将两组跳线切到 5–6。以下命令中的路径需指向本机已核验的备份。

```bash
~/.platformio/penv/bin/python ~/.platformio/packages/tool-esptoolpy/esptool.py \
  --chip esp8266 --port /dev/ttyUSB0 --baud 460800 \
  write_flash 0x0 /path/to/original-esp8266-24d7ebf7cb72.bin
```

## 目录

- `src/main.cpp`：MiniV1 启动、串口、Wi-Fi、UDP 和 OTA。
- `include/LidarCore.hpp`：两字节采样解析、角度修正、分圈和传输编码。
- `include/LidarConfig.hpp`：波特率、角度格数、范围、接收地址和超时配置。
- `tools`：启动、OTA、检查和实机测量工具。
- `test/native`：串口实录回归、传输测试和 ROS 集成测试。
- [验收记录](VALIDATION.md)与[传输协议](PROTOCOL.md)说明实机结果和数据格式。当前验收工具的输出示例位于工程根目录的 `data/local/lidar/`。
