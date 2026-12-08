> 发布整理版已默认关闭调试Wi-Fi，配置与代码保留。以下网络连接和操作记录属于历史试验；当前控制接口见docs/CONTROL_API.md，算法见docs/CONTROL_ALGORITHM.md。

> 当前版本：ESP32端RAMP0.3已烧录并完成落地验证，默认400/900/0、限幅95%。最新启动平顺性结果见RAMP_TUNING.md。

# 落地调试

本轮地面初调已完成，结果见 `GROUND_RESULTS.md`。地面增益为400/900/0；高速验证后的普通配置输出上限95%，低速70%和满输出100%另存profile；下方400/600/0是开始测试时的架空基线。

## 当前连接与参数

- 电脑与ESP32均已加入手机热点 `KOH OnePlus`。
- 本次确认电脑IP为 `10.58.106.75`，ESP32 STA IP为 `10.58.106.99`。热点重连后地址可能改变，可用USB STATUS再查。
- 主控已烧录热点配置；USB拔掉后由电池供电，开机自动连接热点。当前主控禁用、目标及输出均为零。
- 热点私密配置在被忽略的 `include/WifiSecrets.hpp`，未写入本文件。
- 两轮PI初值400/600/0，20 ms周期，输出上限60%；保持原电机/编码器对应关系。
- 用户标定100%占空比约0.45 m/s，代码目标速度上限仍为0.45 m/s。占空比与速度存在死区和负载影响，不能由满占空比速度线性折算低速所需输出。

## 已完成的无线验证

`../../data/motor_control/2026-11-15/raw/wifi_preflight.csv`：3秒162帧，帧序号连续、故障码零、使能及两轮输出始终零；平均控制周期20 ms。UDP命令回执、CSV记录、VOFA+本机转发已接通。

6项Python测试通过，其中包含模拟无线遥测中断后脚本发出STOP的集成测试。

## 实际落地时

1. 保持手机热点与VOFA+运行。VOFA+仍选择UDP、本地1348、JustFloat、Δt=20 ms。
2. USB可拔掉，车由电池供电；放在平整空旷地面，万向轮自由活动。等待主控连接热点。
3. 首次只执行低速直行。先检查能否起步、曲线及明显跑偏，再决定后续参数。

查询或停止（不会自动开启电机）：

```bash
cd /home/jiaqingyang/ros2_ws/MyProject/ESP-firmware/Experiment-MotorControl
python3 tools/pid_client.py --host 10.58.106.99 command STATUS
python3 tools/pid_client.py --host 10.58.106.99 command STOP
```

纯无线零输出检查：

```bash
python3 tools/run_trial.py trials/wifi_preflight.json --host 10.58.106.99
```

已准备的两个实际运动测试，后者在前者分析后单独执行：

```bash
# 0.05 m/s直行3秒，随后STOP并记录2秒。
python3 tools/run_trial.py trials/ground_01.json --host 10.58.106.99
# 0.10 m/s直行3秒，随后STOP并记录2秒。
python3 tools/run_trial.py trials/ground_02.json --host 10.58.106.99
```

每次记录CSV及阶段JSON到根目录的 `data/local/motor_control/captures/`，重名时另存。脚本要求先收到有效遥测再执行ENABLE；遥测超过0.5秒未更新、控制器报告故障或任一轮滤波速度超过0.18 m/s即结束并发STOP。命令心跳正常每100 ms发送；通信彻底中断时还有固件1秒超时禁用。

STOP输出零占空比，车的滑行停止距离需实测；定时测试不保证指定行驶距离。0.18 m/s是前两次低速试验的脚本保护阈值，未改变固件0.45 m/s目标速度范围。

后续已完成地面0.05～0.15 m/s以及反向0.10 m/s测试，详见 `GROUND_RESULTS.md`。

## 重启后加载地面参数（不运动）

```bash
python3 tools/run_trial.py trials/ground_profile.json --host 10.58.106.99
```

当前固件默认为地面400/900/0、限幅95%、RAMP0.3，已完成烧录。各地面profile可切换输出限幅等设置；普通profile只加载参数并停车。

高速补测已覆盖正向0.20～0.45 m/s；推荐工作范围及普通/低速/满输出profile区别见GROUND_RESULTS.md。加载普通profile仍不会运动。
