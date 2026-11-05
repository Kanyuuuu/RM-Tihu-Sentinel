#pragma once

#include <cstdint>
#include "User/Device/GM6020.hpp"
#include "User/Device/M3508.hpp"

struct SwerveModule
{
    GM6020 steering;
    M3508 drive;

    bool steering_received = false;
    bool drive_received = false;

    uint32_t steering_last_rx = 0;
    uint32_t drive_last_rx = 0;
};

struct ChassisVelocity
{
    float vx = 0.0f;  // 前后速度，m/s
    float vy = 0.0f;  // 左右速度，m/s
    float wz = 0.0f;  // 旋转角速度，rad/s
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
    };
    ChassisVelocity target_velocity_{};

    bool allMotorsOnline() const;
    void updateFeedback();  // 更新电机反馈
    void stopMotors();
};


