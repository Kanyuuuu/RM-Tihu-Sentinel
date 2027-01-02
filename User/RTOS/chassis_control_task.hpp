#pragma once

#ifdef __cplusplus
#include "User/Algorithm/chassis_odometry.hpp"
#include "User/Module/chassis.hpp"
#include "User/Module/safety_monitor.hpp"

// 跨任务只读获取最新底盘 2D 里程计与打滑状态快照。
bool peekChassisOdometry(OdometryState& state);

// 跨任务请求重定位 / 清零里程计位姿（下一控制周期生效）。
void requestChassisOdometryReset(const OdometryPose& pose = {});

// 跨任务只读获取最新底盘状态快照与任务心跳（供安全监控使用）。
bool peekChassisStatus(ChassisStatus& status);
TaskHeartbeat readChassisHeartbeat();
uint32_t readChassisNoDelayCount();

extern "C" {
#endif

void Chassis_Control_Task(void* argument);

#ifdef __cplusplus
}
#endif
