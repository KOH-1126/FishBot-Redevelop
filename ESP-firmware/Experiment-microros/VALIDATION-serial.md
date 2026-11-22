# USB 串口基线验证（历史记录）

这是切换 Wi-Fi 之前的串口验证；当前配置见 README.md 和 VALIDATION.md。

验证日期：2026-11-17，Asia/Singapore。

- Ubuntu 22.04.5 / ROS 2 Humble，原生构建 Agent 成功。
- ESP32-D0WD-V3 rev 3.1，4 MB Flash，USB CH340 串口 `/dev/ttyUSB0`。
- PlatformIO 6.2.0，Espressif32 6.12.0，Arduino 2.0.17，Xtensa GCC 8.4.0。
- Client 编译成功：静态 RAM 41,428 / 327,680 字节，Flash 333,717 / 1,310,720 字节。
- 烧录成功，写入内容通过 esptool 哈希验证。
- ROS 图确认节点 `/microros/esp32_client`，以及 heartbeat、command、echo 三个 Topic。

| 测试 | 心跳样本 | 整数回显 | 结果 |
| --- | --- | --- | --- |
| 首次连接 | 1–5 | 与本轮发送值一致 | 通过 |
| Agent 停止 3 秒后重启，第 1 次 | 73–77 | 与本轮发送值一致 | 通过 |
| Agent 停止 3 秒后重启，第 2 次 | 104–108 | 与本轮发送值一致 | 通过 |

重连过程中没有复位 ESP32，心跳计数继续增长。测试完成后停止 Agent、释放串口；
当时 ESP32 保留串口实验固件；当前固件与启动方式已切换为 Wi-Fi UDP。

本机详细记录位于被 Git 忽略的 `artifacts/`：`build_agent.log`、`build_client.log`、
`upload_client.log`、`agent*.log`、`smoke_*.json`、`validation.json` 和 ROS 图快照。

烧录前完整 Flash 备份：`artifacts/esp32-before-microros.bin`，4,194,304 字节。
SHA-256：`59d6103622a824d3830ec80003424365a22464ce7c0795e650fc15e42f1ec4cb`。
恢复方法见 [README.md](README.md)。

本轮覆盖 USB 串口通信与 Agent 进程重启，尚未验证长时间运行、USB 物理拔插、Wi-Fi、
里程计或电机控制。后续合并时需统一 Espressif / Arduino 版本，并加入运动指令超时停车。
