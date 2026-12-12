#pragma once

#ifdef __cplusplus
#include "User/Algorithm/chassis_odometry.hpp"

// 跨任务只读获取最新底盘 2D 里程计与打滑状态快照。
bool peekChassisOdometry(OdometryState& state);

// 跨任务请求重定位 / 清零里程计位姿（下一控制周期生效）。
void requestChassisOdometryReset(const OdometryPose& pose = {});

extern "C" {
#endif

void Chassis_Control_Task(void* argument);

#ifdef __cplusplus
}
#endif
