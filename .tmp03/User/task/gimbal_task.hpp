#pragma once
#include "libxr.hpp"
namespace task
{
// 初始化业务依赖，启动云台控制、XRobot 模块监控和发射线程；运动由原拨杆放行。
void StartGimbal(LibXR::HardwareContainer& hardware);
}
