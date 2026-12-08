# MainProject 实机验收

## 2026-12-07 历史实验：自适应航向融合整定

在净空教室里按 0.35、0.65、1.20 rad/s 进行 10 次左右原地转向。停车前后的雷达扫描配准作为独立角度参考，6 轮用于筛选参数，4 轮留出验证。新旧权重曲线的比较使用录制反馈回放，实车录制期间运行初始参数。

| 权重方案 | 筛选组平均绝对误差 | 留出组平均绝对误差 | 留出组最大绝对误差 |
| --- | --- | --- | --- |
| 初始曲线，实车实测 | 1.16° | 0.52° | 1.56° |
| 静止抑制权重候选，离线回放 | 0.80° | 0.40° | 1.10° |

候选参数为 `α_min=0.35`、`α_max=0.80`、`ω₀=0.92 rad/s`，按两路角速度绝对值较大者在 0.02–0.08 rad/s 之间从零线性升至曲线权重。该轮曾记录于 `data/yaw_fusion/2026-12-07_185730_paired`，本次整理前该目录已不在工程内。候选固件已通过 USB 烧录校验。烧录后进行静止检查，70 帧有效诊断的 IMU 权重和融合角速度均为零。

候选参数上车后，在三档转速各完成左右原地转向一次。六轮的融合角度相对雷达的平均绝对误差为 0.46°，最大为 1.05°。此前原参数在相应六轮中的实测平均为 0.91°、最大为 1.74°。单看中高速四轮，平均为 0.53°，原参数为 0.52°，最大从 1.56° 降至 1.05°。同一批复测数据回放原参数的平均误差估计为 0.64°，说明两次实车测试间的差异也影响了直接比较。该轮结束时采用候选参数。该轮曾记录于 `data/yaw_fusion/2026-12-07_190715_tuned_ab`，本次整理前该目录已不在工程内。

## 2026-12-07 IMU 发布延迟

用同一台上位机通过 Wi-Fi 订阅 `/imu` 和 `/odom`，以接收时间减消息采样时间测量数据延迟。旧版静止测量 12 秒，USB 烧录并重建上位机包后复测 36 秒。测试期间 `/cmd_vel` 无发布者。

| 话题 | 修改前中位 / P95 | 修改后中位 / P95 | 修改后接收频率 |
| --- | --- | --- | --- |
| `/imu` | 87.6 / 133.9 ms | 31.3 / 70.2 ms | 99.83 Hz |
| `/odom` | 26.0 / 52.7 ms | 25.5 / 51.1 ms | 19.97 Hz |

修改后 `/imu` 收到 3594 帧，按消息采样时间计算的最大相邻间隔为 16.14 ms。

## 2026-12-06 合并 IMU 话题

通过 USB 烧录 `MainProject` 的 `fishbot` 固件，写入校验通过。重启后主控通过 Wi-Fi 发送 92 批 IMU 样本，每批 10 帧。上位机在 `/imu` 收到 920 帧去偏角速度和航向四元数，按采样时间戳为 100.00 Hz，同时收到 171 帧 `/odom`。普通话题列表中 `/imu` 是唯一的 IMU 话题。测试期间 `/cmd_vel` 无发布者。

## 2026-12-06 MainProject IMU 无线发布

已烧录 `MainProject` 的 `fishbot` 固件。使用 `start_host.sh --without rviz --without keyboard` 同时运行 Agent、雷达、里程计 TF 和 IMU 发布。静止只读采样约 35 秒，`/imu/data` 收到 3508 帧，按采样时间戳为 100.01 Hz，最大帧间隔 13.55 ms。对照同时间段的 Wi-Fi 原始批数据，标准 ROS 传感器 QoS 订阅未丢样。去偏后的三轴均值约为 `(-0.00028, +0.00032, -0.00050)` rad/s。`/odom` 同时收到 682 帧，约 19.47 Hz。两个话题的时间戳均严格递增，测试期间 `/cmd_vel` 无发布者。

## 2026-11-17 实板验收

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
