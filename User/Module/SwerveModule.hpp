#pragma once

#include <cstdint>
#include "User/Device/GM6020.hpp"
#include "User/Device/M3508.hpp"

#include "User/Control/pid.hpp"

#include "User/Algorithm/swerve_kinematics.hpp"

#include "User/Config/chassis_config.hpp"

class SwerveModule
{
public:
    // module_config 必须比模块对象活得更久。
    // 当前传入的是具有静态生命周期的配置表。
    explicit SwerveModule(const SwerveModuleConfig& module_config);

    // 只读访问安装位置，供底盘逆运动学使用。
    const WheelPosition& position() const;

    // 仅在任务中调用。
    // 成功解析属于本模块的反馈后，同时更新接收状态和时间。
    bool onSteeringFrame(const CanFrame& frame, uint32_t now_ms);
    bool onDriveFrame(const CanFrame& frame, uint32_t now_ms);
    // 仅在初始化时调用一次，绑定两台电机的接收 mailbox。
    bool bindFeedbackMailboxes(
        BspCan& steering_bus,
        BspCan& drive_bus
    );

    // 在控制任务中读取 mailbox，并更新反馈及接收时间。
    void updateFeedback();

    // 查询本模块两台电机的反馈是否都未超时。
    bool isOnline(uint32_t now_ms) const;

    // 接收原始逆解目标，内部完成角度换算和目标优化。
    void setTarget(SwerveWheelTarget raw_target);

    // 复位闭环状态、目标和输出给定。
    void resetControl();

    // 计算控制输出，不负责 CAN 打包和发送。
    void updateDriveControl(float dt_s, uint32_t now_ms);
    void updateSteeringControl(float dt_s, uint32_t now_ms);
    // 直接进行转向电机速度控制，不依赖角度目标。
    // target_rpm 使用电机原始反馈坐标，不乘安装方向。
    // 返回最终写入电机对象的电流给定 raw。
    int16_t updateSteeringSpeedControl(
        float target_rpm,
        float dt_s,
        uint32_t now_ms
    );

    // 只读访问电机，允许查询反馈、创建帧和填帧。
    // 修改电机状态仍由模块内部完成。
    const M3508& drive() const;
    const GM6020& steering() const;
    // 仅由所属控制任务访问。
    PID& steeringSpeedPid();
    const PID& steeringSpeedPid() const;
    
private:
    void resetTarget();

    // 舵轮坐标：输入角度 rad，输出角速度 rad/s。
    float steeringAngleLoop(
        float target_angle_rad,
        float feedback_angle_rad,
        float dt_s
    );

    // 电机坐标：输入转速 RPM，输出电流给定 raw。
    float steeringSpeedLoop(
        float target_rpm,
        float feedback_rpm,
        float dt_s
    );

    // 只引用配置，不复制或修改配置。
    const SwerveModuleConfig& config;

    GM6020 steering_;
    M3508 drive_;
    
    CanRxSlot* steering_mailbox_ = nullptr;
    CanRxSlot* drive_mailbox_ = nullptr;

    PID drive_speed_pid{5.0f, 20.0f, 0.0f, 5000.0f};
    PID steering_speed_pid{12.0f, 30.0f, 0.0f, 5000.0f};

    // 角度外环：输入 rad，输出 rad/s。
    // 初始只使用 P，输出限制为 ±1 rad/s；参数尚待实测。
    PID steering_angle_pid{2.0f, 0.0f, 0.0f, 1.0f};

    // 本模块拥有最终目标和控制所需的运行状态。
    float current_angle_rad = 0.0f;
    SwerveWheelTarget target{};
    bool target_ready = false;

    bool steering_received = false;
    bool drive_received = false;

    uint32_t steering_last_rx = 0;
    uint32_t drive_last_rx = 0;
};
