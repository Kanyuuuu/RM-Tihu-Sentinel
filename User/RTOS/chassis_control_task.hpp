#pragma once

#include <cstdint>
#include "User/Device/GM6020.hpp"
#include "User/Device/M3508.hpp"

#include "User/Control/pid.hpp"

#include "User/Algorithm/swerve_kinematics.hpp"

#include "User/Config/chassis_config.hpp"

struct SwerveModule
{
    // module_config 必须比模块对象活得更久。
    // 当前传入的是具有静态生命周期的配置表。
    explicit SwerveModule(const SwerveModuleConfig& module_config);

    // 只引用配置，不在模块内复制或修改配置。
    const SwerveModuleConfig& config;

    GM6020 steering;
    M3508 drive;

    PID drive_speed_pid{5.0f, 20.0f, 0.0f, 5000.0f};
    PID steering_speed_pid{20.0f, 1.1f, 0.0f, 5000.0f};

    bool steering_received = false;
    bool drive_received = false;

    uint32_t steering_last_rx = 0;
    uint32_t drive_last_rx = 0;

    // 模块运行状态
    float current_angle_rad = 0.0f;
    SwerveWheelTarget target{};
    bool target_ready = false;

    // 接收原始逆解目标，内部完成反馈角度换算和目标优化。
    void setTarget(SwerveWheelTarget raw_target);

    // 清除目标及初始化状态。
    void resetTarget();
    
        // 复位本模块的闭环状态、目标和输出给定。
    void resetControl();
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
};


