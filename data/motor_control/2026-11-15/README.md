# 2026-11-15 小车轮速控制实验数据

归档包含开环台架、PI 整定、地面无斜坡基线和速度斜坡试验。最终地面配置的左右轮增益为 Kp=400、Ki=900、Kd=0，控制周期 20 ms，速度斜坡 0.3 m/s²，常规输出限幅 95%。各试次参数见阶段记录。 [实验固件](../../../ESP-firmware/Experiment-MotorControl/README.md)

## 文件组织

- `raw/`：原始CSV、阶段计划/时间JSON、原有指标JSON的副本；保留14/17通道原始格式。
- `figures/`：实验曲线与分析图。
- `manifest.json`：逐文件源路径、归档路径、大小和SHA-256，归档时逐个验证内容一致。
- `sessions.json`：每个CSV的帧数、字段数、序号缺口、计数复位和故障码。
- `stage_summary.csv` / `.json`：按试验、阶段、左右轮整理的目标、末1秒均速/RMS误差/波动、输出及斜坡参数。
- `final_parameters.json`：最终参数、硬件换算、测试范围及当前构建设置。

复现试验的 JSON 计划见 [trials/](../../../ESP-firmware/Experiment-MotorControl/trials/)。`manifest.json` 的源路径对应 2026-11-20 整理前的位置。

## 曲线与比较

1. [启动前后对比](figures/startup_ramp_comparison.png)：相同400/900/0增益、0.40 m/s命令，加斜坡后启动凸起明显减轻；操作者反馈抽动基本消失。
2. [带斜坡完整响应](figures/ground_12_ramp030_target040.png)：外部命令、内部参考、轮速和PWM，包含普通零速减速。
3. [无斜坡高速阶跃汇总](figures/ground_high_speed_summary.png)：0.20～0.45 m/s各4秒，0.45时接近满输出。
4. [启动原因分析](figures/startup_transient_analysis.png)：原P项冲击、输出回落和积分补偿过程。
5. [低速地面响应](figures/ground_03_pi400_900.png)展示 0.05 → 0.10 → 0.15 → 0.05 m/s 的实测变化。
6. [六档地面轮速跟踪](figures/ground_speed_tracking_last_second.png)汇总各正速度阶段最后一秒的均速、误差和 PWM。
7. [斜坡试次 12 的设备时间曲线](figures/ground_trial_12_wheel_speed_and_pwm.png)对照速度指令、斜坡参考、双轮测量值及 PWM。

## 关键实验索引

| 文件前缀（raw目录） | 内容 |
| --- | --- |
| bench_openloop_01～03 | 8%～50%开环起转观察 |
| bench_right_diagnostic_02 | 右轮±60%短测，反馈有效 |
| bench_pi_dual_01 / 02 | 架空120/400/0与400/600/0对比 |
| ground_01 / 02 | 地面使用架空参数的基线 |
| ground_03_pi400_900 | 地面400/900/0、变速直行 |
| ground_04_final_pi400_900 | 地面±0.10 m/s |
| ground_05～10 | 0.20～0.45 m/s高速验证，逐级放宽输出限幅 |
| ground_11_ramp_smoke | 0.10 m/s斜坡及普通零速减速 |
| ground_12_ramp030_target040 | 0.40 m/s、0.3 m/s²参考斜坡 |
| release_* | 最终关闭Wi-Fi固件的零输出及接口检查（如有） |

## 统计含义与限制

速度为编码器换算的轮缘线速度，不是外部定位速度；不能由此单独证明无打滑。反馈默认40 ms时间常数低通。末1秒统计不等同于无限时长稳态。

历史“进入误差带”采用±max(0.005 m/s, 目标绝对值×5%)。原始图部分使用主机接收时间，启动对比使用设备时间以减少UDP到达抖动影响。

0.45 m/s试验记录丢2帧，停车阶段最后冗余STOP回执一次超时；此前已确认停车，之后又重新确认禁用、零目标、零输出。完整过程见[地面试验记录](../../../ESP-firmware/Experiment-MotorControl/GROUND_RESULTS.md)。

建议常规目标暂不超过0.35 m/s；0.40平均输出约95%，0.45约100%。更换负载、地面或电量明显变化后需重新验证。
