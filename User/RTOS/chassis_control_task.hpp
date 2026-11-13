#pragma once

#include <cstdint>

#include "User/Module/SwerveModule.hpp"

#include "User/Algorithm/swerve_kinematics.hpp"

#include "User/Config/chassis_config.hpp"

class ChassisControl
{
public:
    void init();       // 初始化底盘
    void update();     // 每个控制周期执行一次
    void setEnabled(bool enabled);
    void setTargetVelocity(ChassisVelocity velocity);

private:
    bool enabled_ = false;  // 上电默认不使能
    // 固定顺序：左前、右前、右后、左后。
    SwerveModule modules[4] = {
        SwerveModule{chassis_config::MODULES[0]},
        SwerveModule{chassis_config::MODULES[1]},
        SwerveModule{chassis_config::MODULES[2]},
        SwerveModule{chassis_config::MODULES[3]}
    };
    ChassisVelocity target_velocity_{};

    uint32_t last_control_tick_ = 0;
    bool control_time_ready_ = false;

    bool allMotorsOnline() const;
    void updateFeedback();  // 更新电机反馈
    void stopMotors();
#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_SPEED
    void updateSteeringSpeedDebug();
#endif
};


