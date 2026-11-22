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

## 里程计线性插值

$$
\begin{align}
x_{k+1} &= x_{k} + \dot{x}_k\cdot\Delta t \\
y_{k+1} &= y_{k} + \dot{y}_k\cdot\Delta t \\
\theta_{k+1} &= \theta_{k} + \dot{\theta}_k\cdot\Delta t
\end{align}
$$

