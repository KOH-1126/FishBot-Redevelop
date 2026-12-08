# 快速硬件测试

```bash
# 在Docker中启动micro-ROS Agent
sudo docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged --net=host registry.cn-hangzhou.aliyuncs.com/fishros/micro-ros-agent:humble udp4 --port 8888 -v6
```

```bash
# 启动一个 FishBot 激光雷达相关的 Docker 容器，并允许它访问宿主机硬件、使用图形界面以及进行网络通信。(不太好用，建图时小车会乱飘)
xhost + && sudo docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged -v /tmp/.X11-unix:/tmp/.X11-unix --device /dev/snd -e DISPLAY=unix$DISPLAY -p 8889:8889 registry.cn-hangzhou.aliyuncs.com/fishros/fishbot_laser
```

```bash
# 雷达建图容器
/home/jiaqingyang/ros2_ws/RealBot/fishbot_slam/start_lidar_container.sh
```

```bash
# 宿主机上打开rviz
/home/jiaqingyang/ros2_ws/RealBot/fishbot_slam/start_slam_host.sh
```

```bash
# 建图后保存地图
ros2 run nav2_map_server map_saver_cli -t map -f myroom
```

```bash
# 下载与编译导航代码
git clone https://github.com/fishros/fishbot_nav.git --depth=1
cd fishbot_nav
sudo apt install ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-joint-state-publisher ros-$ROS_DISTRO-robot-state-publisher
colcon build
```



# 配置记录

手机热点下：

服务器（Ubuntu22.04）IP: 10.140.56.75

​	micro-ROS Agent Port: 8888

​	laser Port: 8889

主控板IP: 10.140.56.99

雷达转接板IP: 10.140.56.26



电机 编码器

```Cpp
#include <Arduino.h>
#include <Esp32PcntEncoder.h>
#include <Esp32McpwmMotor.h>
#include "PidController.hpp"

#define TICK2MM 0.103323562367f

Esp32PcntEncoder encoders[2]; // 创建一个数组用于存储两个编码器
Esp32McpwmMotor motor; // 创建一个名为motor的对象，用于控制电机
int64_t lastTicks[2] = {0, 0}; // 用于存储上一次读取的编码器计数器数值
int64_t deltaTicks[2] = {0, 0}; // 用于存储编码器计数器的增量值
int64_t lastUpdateTime = 0; // 用于存储上一次更新时间的时间戳
float current_speed[2] = {0.0f, 0.0f}; // 用于存储两个编码器的速度值

void setup()
{
    // 1.初始化串口
    Serial.begin(115200); // 初始化串口通信，设置通信速率为115200

    // 2.设置编码器和电机 0对应左电机，左编码器，1对应右电机，右编码器
    encoders[0].init(0, 32, 33); // 初始化第一个编码器，使用GPIO 32和33连接
    encoders[1].init(1, 26, 25); // 初始化第二个编码器，使用GPIO 26和25连接
    motor.attachMotor(0, 22, 23); // 将电机0连接到引脚22和引脚23
    motor.attachMotor(1, 12, 13); // 将电机1连接到引脚12和引脚13
    motor.updateMotorSpeed(0, -100); 
    motor.updateMotorSpeed(1, -100); 
}
```



tick计数一圈： 左侧1977.6 右侧1975.1

轮子直径 65 mm

一个脉冲数：0.103323562367 mm

占空比100时，最大速度为±0.45 m/s.



主控板：ESP32-WROOM-32E

雷达转接板：ESP-12F



# 正逆运动学

几何尺寸：

轮子直径 D=65mm，以下公式中的轮子半径 r=D/2=32.5mm；两轮中点到单侧轮子的距离 l=87mm，两轮间距 2l=174mm。

参考资料：EE6221 Mobile Robot

机器人机体坐标系R与惯性坐标系转换关系：
$$
\begin{equation*}
\begin{pmatrix}
\dot{x}\\
\dot{y}\\
\dot{\theta }
\end{pmatrix} =\begin{pmatrix}
\cos \theta  & -\sin \theta  & \\
\sin \theta  & \cos \theta  & \\
 &  & 1
\end{pmatrix}\begin{pmatrix}
\dot{x}_{R}\\
\dot{y}_{R}\\
\dot{\theta }
\end{pmatrix}
\end{equation*}
$$
下标为1的角速度是右轮转速，下标为2的角速度是左轮转速

 ## 正运动学

$$
\begin{gather*}
\dot{x}_{R} =\frac{r}{2}(\dot{\phi }_{1} +\dot{\phi }_{2})\\
\dot{\theta } =\frac{r}{2l}(\dot{\phi }_{1} -\dot{\phi }_{2})
\end{gather*}
$$

## 逆运动学

$$
\begin{gather*}
\dot{\phi }_{1} =\frac{\dot{x}_{R} +l\dot{\theta }}{r}\\
\dot{\phi }_{2} =\frac{\dot{x}_{R} -l\dot{\theta }}{r}\\
\end{gather*}
$$

## 里程计中点积分

$\Delta t$ 取两次有效编码器采样之间的实际时间差，标称为 20 ms。由该时间段的机体前向速度 $\dot{x}_{R,k}$ 和角速度 $\dot{\theta}_k$ 得到 $\Delta s = \dot{x}_{R,k}\Delta t$ 和 $\Delta\theta = \dot{\theta}_k\Delta t$，再用航向中点将位移投影到里程计坐标系。

$$
\begin{align}
x_{k+1} &= x_k + \Delta s\cos\!\left(\theta_k + \frac{\Delta\theta}{2}\right) \\
y_{k+1} &= y_k + \Delta s\sin\!\left(\theta_k + \frac{\Delta\theta}{2}\right) \\
\theta_{k+1} &= \theta_k + \Delta\theta
\end{align}
$$

## 里程计标定

- $k_L$ 对应 `metersPerTick[0]`，表示左轮每个编码器 tick 对应的有效行驶距离，单位为 m/tick。
- $k_R$ 对应 `metersPerTick[1]`，表示右轮每个编码器 tick 对应的有效行驶距离，单位为 m/tick。
- $b$ 对应 `wheelSeparationM`，表示差速模型的有效轮距，单位为 m。它对应运动学公式中的完整轮距 $2l$。

每次实验用结束时的累计计数减去开始时的累计计数，得到左、右轮的有符号计数增量 $\Delta N_L$ 和 $\Delta N_R$。统一计数方向，使每个轮子朝车体前进方向滚动时增量为正。两轮的有符号行驶距离为

$$
s_L = k_L\Delta N_L,\qquad s_R = k_R\Delta N_R.
$$

设 $S$ 为驱动轮轴线中点的实际有符号行驶路程（m），前进为正、后退为负。设 $\Delta\theta$ 为车身实际累计航向角变化（rad），俯视逆时针为正。差速运动学给出

$$
\begin{aligned}
S &= \frac{s_L+s_R}{2}
   = \frac{k_L\Delta N_L+k_R\Delta N_R}{2}, \\
\Delta\theta &= \frac{s_R-s_L}{b}
   = \frac{k_R\Delta N_R-k_L\Delta N_L}{b}.
\end{aligned}
$$

两类实验都记录左右轮的计数增量，并独立测量小车的运动量。

- **直行实验**测量驱动轮轴线中点的起终点距离和实际航向变化。轨迹接近直线时，可用有符号的起终点距离近似 $S$。若车身出现航向偏差，方程中使用实测的 $\Delta\theta$。理想直行时 $\Delta\theta=0$，两轮各自的行驶距离都等于 $S$，即 $k_L\Delta N_L=k_R\Delta N_R=S$。
- **原地旋转实验**测量车身实际转过的累计角度 $\Delta\theta$，包括完整圈数和余角。用 $k_R\Delta N_R-k_L\Delta N_L=b\Delta\theta$ 约束轮距。若确认驱动轮轴线中点基本保持在原处，也可利用 $S\approx0$，即 $k_L\Delta N_L+k_R\Delta N_R\approx0$。

