#pragma once

#include <cstdint>
#include "User/Device/GM6020.hpp"
#include "User/Device/M3508.hpp"

#include "User/Control/pid.hpp"

#include "User/Algorithm/swerve_kinematics.hpp"


struct SwerveModule
{
    GM6020 steering;
    M3508 drive;
    PID drive_speed_pid{5.0f, 20.0f, 0.0f, 3000.0f};
    PID steering_speed_pid{0.0f, 0.0f, 0.0f, 1000.0f};

    bool steering_received = false;
    bool drive_received = false;

    uint32_t steering_last_rx = 0;
    uint32_t drive_last_rx = 0;
};

class ChassisControl
{
public:
    void init();       // 初始化底盘
    void update();     // 每个控制周期执行一次
    void setEnabled(bool enabled);
    void setTargetVelocity(ChassisVelocity velocity);

private:
    bool enabled_ = false;  // 上电默认不使能
    SwerveModule modules[4] = {
        {GM6020{1}, M3508{1}},
        {GM6020{2}, M3508{2}},
        {GM6020{3}, M3508{3}},
        {GM6020{4}, M3508{4}}
    };                      // 左前=1，右前=2，右后=3，左后=4（即顺时针）
    ChassisVelocity target_velocity_{};
    SwerveWheelTarget wheel_targets_[4]{};

    uint32_t last_control_tick_ = 0;
    bool control_time_ready_ = false;

    bool allMotorsOnline() const;
    void updateFeedback();  // 更新电机反馈
    void stopMotors();
};


