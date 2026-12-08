# 发布整理与烧录检查（2026-11-15）

## 本次交付

- 控制循环抽取到WheelControl公共模块，USB与可选Wi-Fi适配器调用同一API；PI、斜坡、编码器换算及最终参数保持一致。
- 普通构建fishbot默认关闭调试Wi-Fi；AP/STA启动、UDP命令/遥测均由编译开关排除。原配置、私密头文件和显式调试环境保留。
- 默认400/900/0、斜坡0.3 m/s²、输出上限95%，上电禁用停车。
- 固件已通过USB烧录到ESP32-D0WD-V3，MAC 88:f1:55:2d:84:e4；烧录工具校验通过。

## 验证

- fishbot与fishbot_wifi_debug均编译成功；本次只烧录fishbot。
- 原生C++ PI测试、参考斜坡测试通过；7项Python协议/串口/记录与断流停车测试通过。
- 普通应用镜像327232字节；SHA-256 `20ad4330973254d013fd9f10baff613e1e8ea9234b1eff90be55cb79b8573cd0`。
- 检查普通镜像不含AP名称、保存的STA名称/密码字符串；Wi-Fi调试镜像仍含AP代码。没有打印或归档私密密码。
- 板端STATUS确认wifi=off、400/900/0、限幅95、斜坡0.3、禁用、零目标、零参考和零输出。
- 非零SPEED在禁用时只改变命令，不产生参考或输出；NaN、越界速度/参数及普通固件的SUB均被拒绝。
- 零目标ENABLE后不刷新心跳，约1秒后禁用、清目标与参考、故障码1；随后清故障并停车。此故障是有意测试，不是遗留故障。
- USB记录91帧，所有帧两轮输出和参考均为零，平均控制dt约20.000 ms；测试后STREAM关闭、串口释放。
- 本轮没有请求非零速度下的启用；模块拆分后的运动性能沿用之前已保存的调参实验，未重新做带动力地面试验。

## 入口

- [算法](CONTROL_ALGORITHM.md)、[API](CONTROL_API.md)、[数据](../../../data/motor_control/2026-11-15/README.md)。
- 原始板测见 [CSV](../../../data/motor_control/2026-11-15/raw/release_wifi_off_preflight.csv) 和 [JSON](../../../data/motor_control/2026-11-15/raw/release_wifi_off_preflight.json)。
- 可重复零输出检查：`~/.platformio/penv/bin/python tools/check_release.py`。
