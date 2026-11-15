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

void loop()
{
    delay(10); // 等待10毫秒
    int16_t dt = millis() - lastUpdateTime; // 计算自上次更新时间以来的时间间隔
    deltaTicks[0] = encoders[0].getTicks() - lastTicks[0]; // 计算第一个编码器的增量值
    deltaTicks[1] = encoders[1].getTicks() - lastTicks[1]; // 计算第二个编码器的增量值
    current_speed[0] = deltaTicks[0] * TICK2MM / dt; // 计算第一个编码器的速度
    current_speed[1] = deltaTicks[1] * TICK2MM / dt; // 计算第二个编码器的速度
    //毫米除以毫秒，等价于米/秒

    lastUpdateTime = millis(); // 更新上一次更新时间的时间戳
    lastTicks[0] = encoders[0].getTicks(); // 更新第一个编码器的上一次计数器数值
    lastTicks[1] = encoders[1].getTicks(); // 更新第二个编码器的上一次计数器数值
    Serial.printf("Speed1: %.2f m/s, Speed2: %.2f m/s\n", current_speed[0], current_speed[1]); // 打印两个编码器的速度值
}
