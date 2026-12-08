> 历史调试说明快照。最终固件默认关闭Wi-Fi；当前使用方式见根目录README.md与docs/CONTROL_API.md。

# 双轮速度 PID 实验

**当前方案：架空验证使用 USB，地面复调使用 Wi-Fi。两者使用同一套控制器和命令；VOFA+ 始终从电脑本地 UDP 1348 接收 JustFloat。**

## 下一轮：USB 架空调试入口

主控与电脑只通过 USB 通信。脚本独占 `/dev/ttyUSB0`，解码串口波形、下发命令并保存 CSV，再转给同一电脑上的 VOFA+：

`ESP32 --USB串口--> pid_client.py --本机UDP--> VOFA+`

这里的 UDP 仅是电脑内两个程序之间的转发，不需要 Wi-Fi 连接。ESP32 的 Wi-Fi 功能保留供地面阶段使用。

1. 固定车身，让左右驱动轮悬空，确保轮子能自由转动。
2. 保持 USB 连接。VOFA+ 选择 **UDP / 本地 0.0.0.0:1348 / JustFloat**，添加波形，绑定通道 0～3。VOFA+ 不打开串口。
3. 关闭 PlatformIO 串口监视器等占用串口的程序，启动：

   ```bash
   cd /home/jiaqingyang/ros2_ws/MyProject/ESP-firmware/Experiment-MotorControl
   ~/.platformio/penv/bin/python tools/pid_client.py --serial /dev/ttyUSB0 shell
   ```

   本机 PlatformIO 的 Python 已安装 pyserial；普通 Python 如需使用，先安装 `tools/requirements.txt`。
4. 脚本启动会先发 STOP，然后开启 50 Hz 遥测；不会自动 ENABLE。退出时 STOP、关闭串口遥测、保存 CSV。
5. 电机与编码器对应关系沿用 `references/FishBot 笔记.md`，方向沿用用户已核对的结论，不再要求重复确认。调试顺序为：测起转门槛 → 单轮速度闭环 → 两轮一起验证 → 地面复调。

单轮开环起转测试命令示例（实际占空比按测试计划设置）：

```text
LIMIT 15
PWM 8 0
ENABLE
STOP
```

`PWM l r` 选择开环占空比模式；`SPEED l r` 选择速度 PID 模式。两者都需要 ENABLE、都受 LIMIT 和 1 秒心跳超时保护。shell 每 200 ms 发送心跳。STOP 清零速度与开环输出并恢复 PID 模式。首次开环从低输出开始，具体起转占空比由实测决定。

仅验证零输出下的数据链路并保存 CSV：

```bash
~/.platformio/penv/bin/python tools/pid_client.py --serial /dev/ttyUSB0 --csv ../../data/local/motor_control/captures/usb_check.csv record --seconds 3
```

地面阶段使用同一个脚本，去掉 `--serial /dev/ttyUSB0`，连接热点后走 Wi-Fi。控制算法、通道编号、CSV 列和 VOFA+ 配置保持一致。


所有速度均为轮缘线速度 **m/s**。左右轮各一个位置式 PID，输出为有符号 PWM 占空比 **-100～100%**。正方向统一定义为小车前进。

- FreeRTOS 控制周期 20 ms（50 Hz），两轮在同一个任务内更新，使用微秒时间戳计算实际 dt。
- PCNT 四倍频累计计数，读取一次后计算增量；MCPWM 保留原电机库和引脚。
- 测速一阶低通时间常数 40 ms，同时上传滤波前后的速度。
- PID 使用实际 dt（秒）、输出限幅、积分贡献限幅、条件积分抗饱和、对测量值求微分。先调 P，再加 I，D 默认 0。
- 当前默认：地面Kp=400、Ki=900、Kd=0，输出限幅±95%，目标速度斜坡0.3 m/s²。架空及历次参数保留在调试记录中。
- 默认禁用、目标速度为零；收到 `ENABLE` 才启用。`SPEED` 本身不会启用电机。
- 1 秒未收到 `PING`/`SPEED`/`ENABLE` 自动禁用并清零目标，恢复通信后需要重新启用。
- 控制间隔超过 60 ms 或编码器读取失败也会禁用；网络与日志均不在控制任务中执行。
- STOP禁用、清参考并输出0，最迟下一控制周期生效；普通SPEED零目标先经过斜坡减速，到内部参考0后清积分、零输出，不主动驻车。
- 参数仅保存在 RAM，复位恢复初值。网络协议用于可信本地调试网络。

## 文件

- `include/RobotConfig.hpp`：引脚、轮径标定、正负方向、频率、限幅、热点配置。
- `lib/PidController/`：不依赖 Arduino 的 PID 实现。
- `src/main.cpp`：控制任务、PCNT 初始化、Wi-Fi UDP 与串口命令。
- `tools/pid_client.py`：USB/UDP 交互调参、200 ms 心跳、CSV 保存、VOFA+ 转发；USB 需要 pyserial，UDP 仅使用 Python 标准库。

## 构建与烧录

```bash
cd /home/jiaqingyang/ros2_ws/MyProject/ESP-firmware/Experiment-MotorControl
~/.platformio/penv/bin/pio run
~/.platformio/penv/bin/pio run -t upload --upload-port /dev/ttyUSB0
~/.platformio/penv/bin/pio device monitor --port /dev/ttyUSB0 --baud 115200
```

固定 PlatformIO espressif32 8.0.0（本机 Arduino-ESP32 3.3.12 / ESP-IDF 5）。原 MCPWM 库使用旧驱动，编译会有弃用提示。PCNT 使用新版驱动的累计计数及溢出补偿，避免原库分开读取软件累计量与硬件计数的竞态。

## Wi-Fi 连接

默认 ESP32 创建热点：

- SSID：`FishBot-PID`
- 密码：`fishbotpid`
- ESP32 IP：`192.168.4.1`
- 命令端口：UDP `1347`

电脑连接此热点后可调试；热点本身不提供互联网。若希望电脑保持现有网络，将 `include/WifiSecrets.example.hpp` 复制为 `include/WifiSecrets.hpp`，填写 **2.4 GHz** 路由器/手机热点信息再烧录。设备同时保留 AP。串口 `STATUS` 可查看 STA IP，客户端使用 `--host <STA-IP>`。私密配置已加入 `.gitignore`。

## 地面阶段：Wi-Fi + VOFA+ 波形 + Python 调参和记录

数据流：`ESP32 --Wi-Fi UDP--> Python:1349 --本机UDP--> VOFA+:1348`。
Python 同时保存 CSV，我们之后可直接读取文件分析，无需依赖截图。

1. VOFA+ 选择 **UDP**，本地接收地址 `0.0.0.0`（或 `127.0.0.1`），本地端口 **1348**，协议 **JustFloat**，开启接收。
2. 在同一台电脑运行（工作目录为 Experiment）：

   ```bash
   python3 tools/pid_client.py shell
   # STA 模式：python3 tools/pid_client.py --host <ESP32-IP> shell
   ```

3. 脚本订阅 UDP 1349，转发纯 JustFloat 到 `127.0.0.1:1348`，并自动保存到 `data/local/motor_control/captures/时间.csv`。若 VOFA+ 版本要求填写远端地址，可填 `127.0.0.1`；本方案只需接收，无需通过 VOFA+ 发送命令。
4. 添加波形图，将前四个通道绑定到 Y 轴。两轮目标相同时通道 0、1 重合，显示其中一个目标和两条反馈即可。
5. 当前用户已确认电池开启。地面测试前先停车、完成无线链路检查，再按计划启用目标速度。

交互命令示例（以下最后两行会请求运动，应留到实际调试时执行）：

```text
STATUS
PID B 400 600 0
LIMIT 60
SPEED 0.10 0.10
ENABLE
```

`STOP` 停车；`quit` 或 Ctrl-C 会发 STOP 并保存 CSV。shell 启用后每 200 ms 发送心跳；只要 shell 保持运行就会继续维持启用状态。进程异常退出/网络断开后固件在 1 秒左右禁用。超时后重新 `SPEED` 并 `ENABLE`；心跳不会自动重新启用。

仅记录 30 秒，不启用电机：

```bash
python3 tools/pid_client.py record --seconds 30
```

自定义 CSV 文件：

```bash
python3 tools/pid_client.py --csv ../../data/local/motor_control/captures/trial01.csv shell
```

## JustFloat 通道（从 0 开始）

当前每帧17个小端float32 + `00 00 80 7F`帧尾，共72字节（客户端兼容旧14通道60字节帧），名义 50 帧/秒（UDP 可能丢帧）。

| 通道 | 名称 | 单位/说明 |
| --- | --- | --- |
| 0 | 左目标速度 | m/s |
| 1 | 右目标速度 | m/s |
| 2 | 左实际速度 | m/s，滤波后，PID 反馈 |
| 3 | 右实际速度 | m/s，滤波后，PID 反馈 |
| 4 | 左输出 | %，取整后的逻辑占空比 |
| 5 | 右输出 | %，取整后的逻辑占空比 |
| 6 | 左原始速度 | m/s |
| 7 | 右原始速度 | m/s |
| 8 | 实际控制周期 | ms |
| 9 | 使能状态 | 0/1 |
| 10 | 故障码 | 0正常；1命令超时；2控制周期异常；3编码器读取失败 |
| 11 | 帧序号 | 可检测丢帧 |
| 12 | 主控时间 | 开机后秒数 |
| 13 | 输出限幅 | % |
| 14 | 左内部参考 | m/s，斜坡后PID实际目标 |
| 15 | 右内部参考 | m/s，斜坡后PID实际目标 |
| 16 | 斜坡变化率上限 | m/s²，0为旁路 |

占空比通道是统一“车前进为正”坐标下的值，实际 GPIO 方向再乘 `motorSign`。

## 底层接口

UDP 每个数据报一条 ASCII 命令，不要求换行；串口 115200 使用同一命令集，每行一条。默认只输出回执；`STREAM 1` 开启 FireWater 文本遥测，`STREAM 0` 关闭。脚本区分 `d:` 数据行与 `OK`/`ERR` 回执，再转成同样的 JustFloat 帧。串口 TX 使用缓冲区，拥塞时丢弃遥测帧。命令大写，UDP 请求方收到文本 `OK ...` 或 `ERR ...` 回执。

| 命令 | 行为 |
| --- | --- |
| `SUB 1348` | 将纯二进制遥测发往请求方 IP:1348；不启用，不刷新心跳 |
| `STREAM 1` / `STREAM 0` | 仅 USB：开启/关闭串口波形；不启用、不刷新心跳 |
| `PWM 8 0` | 选择开环模式，左右占空比 8%、0%；受 LIMIT 限幅，刷新心跳，不自动启用 |
| `STATUS` | 查看参数/IP/使能/故障；不刷新心跳 |
| `SPEED 0.1 0.1` | 选择 PID 模式并设置左右目标，范围各 ±0.45 m/s；刷新心跳，不自动启用 |
| `PID L 400 600 0` | 设置左轮 Kp Ki Kd；R 右轮，B 两轮；清 PID 状态 |
| `RAMP 0.3` | 参考变化率上限，m/s²；0为关闭斜坡，范围0～2 |
| `LIMIT 30` | 占空比上限，(0,100]；清 PID 状态 |
| `ENABLE` | 启用，清故障并刷新心跳 |
| `PING` | 刷新心跳，不改变启用状态 |
| `STOP` | 禁用并清零目标 |

Kp 单位为 `%/(m/s)`，Ki 为 `%/m`，Kd 为 `%/(m/s²)`。网络拒绝 NaN、Inf、越界值及额外参数。Wi-Fi 只有一个遥测订阅者，新的 SUB 替换旧订阅；USB STREAM 独立于 Wi-Fi 订阅。Python 转发让 CSV 与 VOFA+ 共用同一份数据。

直接连接 VOFA+ 也可以：VOFA+ 在无线网卡本地端口 1348 接收，运行 `python3 tools/pid_client.py command SUB 1348` 即可让 ESP32 直接发送。此时不要同时运行 shell/record，否则新订阅会改变目标端口；如需调参、持续心跳及记录，使用推荐的 Python 转发方案。

## 已确认的电机与编码器对应关系

依据 `references/FishBot 笔记.md` 及用户确认，后续直接沿用：

| 编号 | 车轮 | 电机 GPIO | 编码器 GPIO |
| --- | --- | --- | --- |
| 0 | 左轮 | 22、23 | 32、33 |
| 1 | 右轮 | 12、13 | 26、25 |

当前代码与上述记录一致，方向不再重复核对。右轮速度为零时，应区分未起转与反馈链路异常，不能仅据速度为零推断映射错误。左右轮 PID 参数可分别设置。

当前测试数据与结论见 `TUNING_LOG.md`。

USB 供电可验证固件与网络；电池关闭时无法验证电机输出、编码器电源或实际速度响应。轮子标定暂沿用原代码同一个米/tick，后续可分别标定。

## 验证

```bash
g++ -std=c++11 -Wall -Wextra -Werror -I lib/PidController lib/PidController/PidController.cpp test/native/pid_test.cpp -o /tmp/fishbot_pid_test
/tmp/fishbot_pid_test
~/.platformio/penv/bin/python -m unittest discover -s test/native -p 'test_*.py'
```

参考：[VOFA+ FireWater 格式](https://www.vofa.plus/docs/learning/dataengines/firewater/)、[VOFA+ JustFloat 格式](https://www.vofa.plus/docs/learning/dataengines/justfloat/)、[ESP-IDF PCNT 累计计数](https://docs.espressif.com/projects/esp-idf/en/v5.3/esp32/api-reference/peripherals/pcnt.html)、[Arduino ESP32 Wi-Fi](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/wifi.html)。

### 本次验证记录

- 固件编译并烧录 `/dev/ttyUSB0` 成功；实际芯片 ESP32-D0WD-V3。
- USB 串口读取默认状态：禁用、左右目标/输出均零、无故障；连续 5 次状态读取控制周期为 20.000 ms（空载、无无线数据流时）。
- 板端拒绝 NaN 和超范围速度；PID 参数及 STOP 命令返回正确。
- 零目标下验证 ENABLE 后停止心跳，1.15 秒后状态为禁用、命令超时故障、输出均零；随后清故障并恢复禁用状态。
- 上次电脑 Wi-Fi 扫描已发现 `FishBot-PID`。
- 原生 PID 数学测试及 3 项 Python 测试通过，包含实际本机 UDP 接收、CSV 保存与 VOFA+ 数据包转发。
- 尚未连接热点验证无线端到端收发，也未验证 VOFA+ 实际绘图及带电池电机响应。

### USB 准备验证记录

- USB 遥测、串口回执分流、CSV 记录与本机 VOFA+ 转发已加入；最新固件已烧录。
- 真实 USB 零输出预检：`../../../data/motor_control/2026-11-15/raw/usb_preflight.csv`，3 秒内 152 帧，序号无丢帧。
- 控制周期最小/平均/最大约 19.996 / 20.000 / 20.003 ms；左右目标、占空比、使能及故障全程为零。
- 5 项 Python 测试通过，新增伪终端分片串口数据与命令回执交错测试。
- 预检结束已关闭 STREAM 并释放串口，没有后台调参进程。VOFA+ 实际界面绘图留到下一轮确认。

## 重复试验与数据分析

`tools/run_trial.py` 可读取试验 JSON（或旧试验记录中的 plan）运行有限时长的 USB 或 Wi-Fi 测试，自动发送心跳、记录 CSV 与阶段时间，退出执行 STOP。现有数据重名时自动另存，避免覆盖。默认 USB，指定 `--host <ESP32-IP>` 使用 Wi-Fi。脚本在有效遥测到达后才进入试验；遥测超时、故障或超出试验速度阈值时结束并发送 STOP。

```bash
# 此命令会实际转轮；仅在架空并准备好测试时运行。
~/.platformio/penv/bin/python tools/run_trial.py ../../../data/motor_control/2026-11-15/raw/bench_pi_dual_02.json
python3 tools/analyze_trial.py ../../../data/motor_control/2026-11-15/raw/bench_pi_dual_02 --plot
```

统计中的稳态值取每段最后1秒；“进入误差带”使用 ±max(0.005 m/s, 目标绝对值的5%)，不是所有速度下都严格采用±5%。绘图使用主机接收时间，反馈为40 ms低通后的速度。

## 落地调试

连接现状、无线验证结果、限时直行测试见 `GROUND_TUNING.md`。当前电脑和主控共用手机热点，ESP32地址为10.58.106.99；VOFA+配置保持不变。

地面初调及高速验证见 `GROUND_RESULTS.md`：两轮400/900/0；普通profile限幅95%，低速70%和满输出100%另存；可用 `trials/ground_profile.json` 通过Wi-Fi加载（不运动）。当前烧录版本默认地面400/900/0、95%限幅和RAMP0.3。

## 启动平顺性更新（已烧录、实测）

新增ESP32端速度参考斜坡，默认 `RAMP 0.3` m/s²；控制器默认更新为地面400/900/0、限幅95%。普通SPEED调速和零速指令经过斜坡，STOP/故障禁用立即清参考、零输出。源码、测试、烧录和落地验证已完成；操作者反馈起步抽动基本消失。

前14通道保持原义，新增14/15=左右内部参考（m/s），16=RAMP（m/s²），新帧72字节。客户端兼容旧60字节帧。详细语义与对比计划见 `RAMP_TUNING.md`。

地面profile已加入 `RAMP 0.3`，当前主控已安装新版固件。旧地面阶跃试验是在无斜坡固件上执行；新版固件若要复现阶跃，应明确设置 `RAMP 0`。
