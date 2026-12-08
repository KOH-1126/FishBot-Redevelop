# ImuCalibration 标定固件

用于确认陀螺仪型号、采集静置零偏和测量实车转角。日常运行使用 [MainProject](../MainProject/README.md)，该固件在板端完成航向融合。

| 环境 | 接口 | 用途 |
| --- | --- | --- |
| `imu_raw` | USB 串口，115200 baud | 静置零偏与原始数据采样 |
| `fishbot` | Wi-Fi micro-ROS，`/imu/gyro_samples` | 转角 GUI 的无线批采样 |

以下 PlatformIO 命令从仓库根目录下的 `ESP-firmware/ImuCalibration` 执行。将示例中的 `/dev/ttyUSB0` 替换为实际串口。

## 实板识别与串口采样

在随附原理图标注的 GPIO18（SDA）和 GPIO19（SCL）上，实机只有 I²C 地址 `0x6A` 应答，`WHO_AM_I` 寄存器 `0x0F` 返回 `0x6A`。`0x68` 和 `0x69` 均未应答。[IMU 原理图](<../../references/原理图/FishBot_V1.8_04_传感器（IMU与超声波）.png>)

鱼香 ROS 的 V1.8 原理图将同一组引脚上的 U13 标为 LSM6DS3TR-C，SA0 接地。固件据此启用 LSM6DS3TR-C 配置。[鱼香 ROS V1.8 原理图](https://fishros.org.cn/forum/topic/894/fishbot%E4%B8%BB%E6%8E%A7%E6%9D%BF%E5%8E%9F%E7%90%86%E5%9B%BE%E5%BC%80%E6%BA%90%E5%88%86%E4%BA%AB)

| 实机参数 | 设置 |
| --- | --- |
| I²C | SDA GPIO18，SCL GPIO19，100 kHz |
| 陀螺仪量程和芯片输出频率 | ±250 °/s，原生 104 Hz，`CTRL2_G (0x11) = 0x40` |
| 陀螺仪硬件低通 | 33 Hz LPF2，`CTRL4_C (0x13) = 0x00`，`CTRL7_G (0x16) = 0x00`，关闭可选 LPF1 和高通，启用高性能模式 |
| 三轴数据读取 | `CTRL3_C (0x12) = 0x44`，开启数据锁存和地址自增。轮询 `STATUS_REG.GDA`，从 `OUTX_L_G` 连续读取三轴 |
| 串口目标输出频率 | 100 Hz。ESP32 每个 10 ms 时间窗读取一组就绪的原始数据，空窗跳过 |
| 时间戳 | `time_s` 为 ESP32 启动后经过的秒数，在读到数据就绪时记录 |
| 角速度 | 使用芯片自身的 XYZ 轴，原始计数乘以 0.00875 × π / 180，单位 rad/s |

`imu_raw` 会写入并回读配置，确认一致后才输出数据。串口日志以 `#` 开头，采样行采用 CSV，列名为 `time_s,gx_raw,gy_raw,gz_raw,gx_rad_s,gy_rad_s,gz_rad_s`。保留原始计数和单位换算，积分时使用相邻行的实际 `time_s` 差值。

标定固件通过相对链接复用主控的陀螺仪驱动及 I²C、量程、硬件输出频率和滤波设置。 [ImuConfig.hpp](../MainProject/lib/FishBotGyro/src/ImuConfig.hpp)

固件也支持在 `0x68` 或 `0x69` 读取 MPU 的 `WHO_AM_I (0x75)`，返回 `0x68` 识别为 MPU6050，返回 `0x70` 识别为 MPU6500。两个 MPU 型号使用 ±250 °/s 和 100 Hz，陀螺仪低通分别为 42 Hz 和 41 Hz。`imu_raw` 是独立的采样环境，正常运行固件使用 `fishbot`。

```bash
~/.platformio/penv/bin/pio run -e imu_raw
~/.platformio/penv/bin/pio run -e imu_raw -t upload --upload-port /dev/ttyUSB0
~/.platformio/penv/bin/pio device monitor -e imu_raw -p /dev/ttyUSB0
```

查看串口后关闭监视器，再运行[静置采集节点](../../ros2_packages/fishbot_imu/README.md#step-5-静置采样)，让采集节点独占串口。既有记录和零偏结果见 [IMU 归档](../../data/README.md#imu-静置零偏)。

寄存器和滤波带宽依据 [LSM6DS3TR-C 数据手册](https://www.st.com/resource/en/datasheet/lsm6ds3tr-c.pdf)、[ST AN5130 表 11](https://www.st.com/resource/en/application_note/dm00472670-lsm6ds3trc-alwayson-3d-accelerometer-and-3d-gyroscope-stmicroelectronics.pdf#page=17)、[MPU6050 寄存器手册](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)和 [MPU6500 寄存器手册](https://www.dessy.ru/include/images/ware/pdf/m/MPU-6500-Register-Map.pdf)。实机结果见 [IMU 验证记录](VALIDATION.md#imu-型号与采样实机验证)。

## 无线转角采集

使用 [Wi-Fi 模板](include/WifiSecrets.example.hpp)创建本机配置，填写与 Agent 相通的 2.4 GHz 网络和备用地址。主控与标定版使用同一 [Agent 发现机制](../MainProject/README.md#自动发现-agent)。

```bash
~/.platformio/penv/bin/pio run -e fishbot
~/.platformio/penv/bin/pio run -e fishbot -t upload --upload-port /dev/ttyUSB0
../../scripts/run_agent.sh
```

首次运行 Agent 前，可在另一个终端从仓库根目录执行 `./scripts/build_agent.sh`。Agent 运行后按 [Step 6 转角采集](../../ros2_packages/fishbot_imu/README.md#step-6-转角采集-gui)启动 GUI。

`fishbot` 以约 100 Hz 采集陀螺仪，每 10 帧可靠发布一组 `std_msgs/msg/Float64MultiArray`。每行按 `timestamp_s, gx_raw, gy_raw, gz_raw, gx_rad_s, gy_rad_s, gz_rad_s` 排列。使用 ESP32 单调采样时间进行积分。

无线标定版还发布编码器 `/odom`，由主机[转发里程计 TF](../../ros2_packages/fishbot_odometry/README.md)。`/cmd_vel` 支持差速底盘的 `linear.x` 和 `angular.z`，沿用主控的[轮速约束和停车逻辑](../MainProject/README.md#速度接口)。两轮目标分别限制在 ±0.45 m/s。指令超时为 5 秒，零速命令会在下个控制周期撤去 PWM。以 0.16367 m 有效轮距计算，纯旋转指令的运动学上限约为 5.50 rad/s，实车可用转速以试验工况为准。

## 代码与验证

[PlatformIO 配置](platformio.ini)定义两个环境，[串口采样入口](src/imu_raw/)负责输出原始陀螺仪记录，[MicroRos.cpp](src/MicroRos.cpp)负责无线发布。控制参数见 [RobotConfig.hpp](include/RobotConfig.hpp)。

```bash
~/.platformio/penv/bin/pio run -e fishbot
../../scripts/test_native.sh .
```

原生测试使用构建生成的 micro-ROS 消息头。实机型号确认、静止采样与无线采样记录见 [VALIDATION.md](VALIDATION.md)。
