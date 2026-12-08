# 2026-11-17 里程计发布验收

本文保留 [MainProject](../MainProject) 的历史验收记录。

已通过 USB `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` 烧录 `fishbot` 固件，烧录工具校验成功。Agent 在本机 UDP 8888 运行，实际 ROS 数据通过 Wi-Fi 传输。全程没有发布 `/cmd_vel`，没有主动驱动小车。

| 检查 | 结果 |
| --- | --- |
| 原生测试 | pid、ramp、kinematics_odom、wheel_control、ros_odometry 五组通过 |
| 固件构建/烧录 | 成功；RAM 83656 / 327680 字节，Flash 1049131 / 1310720 字节 |
| micro-ROS 包上限 | 已核对生成头文件，1024 字节 |
| 实际消息 | `/fishbot` 发布 `/odom`，`nav_msgs/msg/Odometry`，reliable/volatile |
| 父/子坐标系 | `odom` / `base_footprint`，全部正确 |
| 更新/发布目标 | 50 Hz 积分 / 20 Hz 发布 |
| 接收观测 | 35.183 秒，618 帧，平均 17.537 Hz |
| 时间戳 | 全部严格递增，与主机系统时间基准一致 |
| 采样到接收的数据年龄 | 1.647–495.362 ms，含 Wi-Fi 延迟，不能视为单独的校时误差 |
| 最大接收间隔 | 527.795 ms；当前热点有抖动，不保证硬实时频率 |
| 静止数据 | 首末采样的 x/y、机体线速度和角速度为零；全程线速度最大绝对值为零，四元数单位化 |
| 周期校时 | 串口观察到成功校时，测试跨过 30 秒校时周期；无 Agent 丢失日志 |

本次未验证运动中的轮径/轮距标定、真实里程计精度、协方差标定或完整 Nav2 导航。固件不广播 TF；上位机需由唯一来源发布 `odom → base_footprint`，并配置其余机器人坐标变换。

本机热点实测发现短探测超时容易误触发重连，现允许 250 ms 探测/校时等待；带协方差的消息改用 1024 字节包上限以减少分片，可靠发送等待 ACK 最多 50 ms。电机闭环任务保持独立运行。

## 重现

```bash
cd /home/jiaqingyang/ros2_ws/MyProject/ESP-firmware/MainProject
~/.platformio/penv/bin/pio run -e fishbot
../../scripts/test_native.sh
# Agent 未运行时先在另一个终端执行 ../../scripts/run_agent.sh
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
python3 ../../scripts/check_odometry.py --duration 35 --timeout 60
```

本次烧录的 `firmware.bin` SHA-256：`720a30ed8cdbb73f0432c93fead3438b9dc0b1eb671f375329f20ae848e6d0f7`。

## 2026-11-22：更新 Agent 地址并确认主控名称

热点网段变化后，电脑地址为 `10.140.56.75`，主控地址为 `10.140.56.99`。
更新前串口仍打印 Agent `10.58.106.75:8888`，因此无法建立 micro-ROS 会话。
通过 USB 读取的原始 Flash 也未包含 `fishbot-main-board` 字符串，说明板上尚未包含当前改名代码。

将本地 `include/WifiSecrets.hpp` 的 `MICRO_ROS_AGENT_IP` 更新为 `10.140.56.75`，
沿用 `RobotConfig.hpp` 中的 `fishbot-main-board` 名称，构建并通过
`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` 烧录当前固件，写入哈希校验通过。
启动串口实际确认：

```text
Connecting Wi-Fi; micro-ROS Agent 10.140.56.75:8888, domain 0
Wi-Fi connected; hostname fishbot-main-board, ESP32 IP 10.140.56.99, RSSI -51 dBm
micro-ROS connected: /cmd_vel (Twist), /odom (Odometry)
Agent time synchronized; /odom publishing at 20 Hz
```

验证结果：原生五组测试全部通过；35.058 秒收到 696 帧里程计，平均 19.824 Hz，
时间戳严格递增、坐标系和数值有效、时间基准与电脑一致；跨过一次 30 秒周期校时。
独立 10 秒检查收到 99 帧 `/scan` 和 196 条 `odom → base_footprint` TF。
检查工具未发布 `/cmd_vel`，实测最大里程计线速度为零。

原始 4 MiB Flash 备份、构建/烧录日志、更新前后串口记录、固件及检查结果保存在
`../../data/local/firmware/2026-11-22_201459_main_controller/`（Git 忽略的本地目录；Flash 备份可能包含网络凭据）。
新固件 SHA-256：`fbd8bdbde3e212d90b37169d458d5fc2901e2f9d24234523eb8c554fe78b37ac`。
地址是本次热点分配结果；以后电脑地址变化时，仍需同步更新主控的 Agent 目标。

## 2026-11-22：主控自动发现 Agent

已构建并通过 USB 烧录支持自动发现的新固件，写入哈希校验通过。
电脑入口 `scripts/run_agent.sh` 默认同时运行 UDP 8890 发现服务，
`start_host.sh` 自动复用该入口并检查发现端口冲突；原 Agent UDP 数据端口不变。
板端从有效回复的源地址和 Agent 端口选择目标，连接成功后停止发现，
断开后先撤去电机输出并销毁旧会话，再重新发现。固定 IP 配置作为备用。

实板验证：

| 检查 | 结果 |
| --- | --- |
| 首次自动发现 | 串口确认 `Agent discovered at 10.140.56.75:8888` 并连接、校时成功 |
| 发现后持续里程计 | 35.043 秒，680 帧，19.376 Hz；时间戳、坐标系、数值和校时均通过 |
| 无发现服务时的回退 | 关闭发现服务后重启主控，仍能连接配置中的备用 Agent |
| 已连接时出现另一个 Agent | 保留原连接，无切换或 Agent 丢失日志 |
| 非默认 Agent 端口 | 不改板端配置，重启主控后自动发现并连接 `10.140.56.75:18888` |
| Agent 丢失后的恢复 | 关闭 18888 Agent 后，自动重新发现并连回原 8888 Agent |
| 收尾检查 | 5 秒收到 101 帧 `/odom`、100 条里程计 TF、50 帧 `/scan`，最大里程计线速度为零 |
| 自动测试 | 原生六组、电脑端 Python 六项全部通过；覆盖错误报文和进程退出/端口冲突 |

验证未发布移动指令。未实际重启手机热点或切换整个网段；实板通过改变 Agent 端口验证了目标发现和重连，
IP 的选择来自回复包的源地址，而不是备用配置字符串。
当前仍使用原有 8888 Agent，已为这次尚未重启的旧启动会话附加发现服务；该服务随原 Agent 退出。
以后重新运行 `scripts/start_host.sh` 或 `scripts/run_agent.sh` 时，将自动管理 Agent 与发现服务的共同生命周期。
临时 18888 Agent 已退出。

串口、构建/烧录、发现/回退/重连及只读检查记录保存在
`../../data/local/firmware/2026-11-22_203945_agent_discovery/`。
烧录固件 SHA-256：`78d8e13cb59f73ae0cb3f7d6b044f32e4fcbdf3719b2cb354bea2f9bd4071938`。
上一版已验证固件保留在 `../../data/local/firmware/2026-11-22_201459_main_controller/firmware.bin`。

## IMU 型号与采样实机验证

2026-12-06，在 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` 上烧录 `imu_raw`，写入校验通过。本节记录 Step 5 使用该采样固件时的结果。`fishbot` 环境也通过编译。

| 检查 | 实机结果 |
| --- | --- |
| I²C 与型号 | GPIO18/19、100 kHz，仅 `0x6A` 应答。`WHO_AM_I (0x0F) = 0x6A`，与 V1.8 原理图的 LSM6DS3TR-C 相符。MPU 地址 `0x68`、`0x69` 均无应答 |
| 配置回读 | `CTRL2_G = 0x40`，`CTRL3_C = 0x44`，`CTRL4_C = 0x00`，`CTRL7_G = 0x00`。陀螺仪 ±250 °/s，芯片原生 104 Hz，33 Hz LPF2 |
| 串口采样 | 20.624 s 内收到 2064 行，按首尾时间戳计算为 100.03 Hz，每个 10 ms 时间窗一行 |
| 时间戳 | 秒，严格递增。相邻间隔 8.000–12.019 ms，中位数 9.992 ms |
| 单位换算 | 逐行验证三轴，CSV 中的 rad/s 与 `原始计数 × 0.00875 × π / 180` 一致到输出舍入精度 |
| 量程 | 静止采样未触及原始计数上下限，动态工况饱和仍待实车测量 |

原始串口记录保存在本机 `.pio/imu-step3/serial.log`。烧录固件 SHA-256 为 `8f38e670475e247092efe5f6ac4ef35e063b82ae2e86fbd4e14eafdc15d2300d`。

## Step 6 无线采样验证

2026-12-06，已烧录带 IMU 采样的 `fishbot` 环境。使用原有 Wi-Fi 配置自动连接 micro-ROS Agent，GUI 经 `/imu/gyro_samples` 在 38.090 秒内收到 3810 个静止样本，按 ESP32 时间戳计算为 100.00 Hz，最大相邻间隔 13.244 ms。动态转角实验待实测。
