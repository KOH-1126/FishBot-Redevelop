# Wi-Fi UDP 实机部署记录

验证日期：2026-11-17，Asia/Singapore。
之前的串口基线已归档到 [VALIDATION-serial.md](VALIDATION-serial.md)。当前固件已切换为 Wi-Fi。

## 环境与部署

- Ubuntu 22.04.5 / ROS 2 Humble，复用已构建的原生 Agent，传输切换为 `udp4 --port 8888`。
- 当前热点工作在 2412 MHz（2.4 GHz），Ubuntu IPv4 为 `10.58.106.75`。
- Agent 记录的 ESP32 UDP 对端 IP 为 `10.58.106.99`，监听地址为 `0.0.0.0:8888`。
- ESP32-D0WD-V3 rev 3.1，4 MB Flash；PlatformIO 6.2.0，Espressif32 6.12.0 / Arduino 2.0.17。
- 最终 Wi-Fi 固件编译、烧录与 esptool 哈希验证通过：静态 RAM 65,028 / 327,680 字节，
  Flash 802,413 / 1,310,720 字节。
- 凭据从已有电机实验复制到本机 `include/WifiSecrets.hpp`，该文件权限为 600、被 Git 忽略。

## 实机验证

| 检查 | 结果 |
| --- | --- |
| 无线 ROS 节点及 Topic | `/microros/esp32_client` 与 heartbeat、command、echo 可见 |
| 30 秒观察（包含连接等待） | 收到 49 个递增心跳，计数 0–48，47 次正确整数回显 |
| 最终固件在观察期内的会话 | 首次建立后未出现额外的会话重建 |
| 停止 UDP Agent 5 秒后重启 | 自动恢复，心跳 101–105，整数回显通过 |
| ESP32 是否因 Agent 重启而复位 | 没有，心跳计数继续增长 |
| 测试是否使用 USB 串口传输 ROS | 没有，Agent 运行 UDP4，串口无人占用 |

最初直接沿用串口版 100 ms 探测超时，在热点上出现频繁会话重建。
最终固件改为已连接时每秒探测一次、超时 250 ms、连续三次失败才销毁会话，
上表验证使用这个最终固件。Wi-Fi 断开时立即离开通信状态，等待网络恢复并每 10 秒重试。

## 交付状态与边界

ESP32 已保留 Wi-Fi 固件。测试结束已停止 Agent；运行 `./scripts/run_agent.sh` 即可恢复通信。
USB 物理线本轮仍连接用于烧录 / 供电；已经验证数据通过网络传输，没有执行物理拔线测试。
提供独立电源后即可拔掉与电脑的 USB 数据线，再运行 smoke test 验证实际使用状态。
尚未实测热点关闭 / 恢复、长时间运行、里程计或电机控制。

本机证据保存于忽略提交的 `artifacts/`：`upload_wifi_client.log`、`agent_wifi*.log`、
`smoke_wifi_stability.json`、`smoke_wifi_reconnect_1.json`、`validation_wifi.json`，
以及 `ros2_wifi_nodes.txt`、`ros2_wifi_topics.txt` 和 `udp_wifi_socket.txt`。
`smoke_wifi_initial.json` 与早期 Agent 日志属于调整探测超时前的首次连通记录。

原程序完整 Flash 备份 `artifacts/esp32-before-microros.bin` 保持不变，SHA-256 校验通过：
`59d6103622a824d3830ec80003424365a22464ce7c0795e650fc15e42f1ec4cb`。
恢复方法见 [README.md](README.md)。
