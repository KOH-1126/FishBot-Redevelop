#pragma once

// Wi-Fi/ROS 只在 Arduino loop 任务中运行，不阻塞独立的轮速控制任务。
namespace MicroRos {
void begin();
void update();
}
