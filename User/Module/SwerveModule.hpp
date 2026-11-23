#pragma once

#include <cstdint>
#include <optional>

#include "User/Algorithm/swerve_kinematics.hpp"
#include "User/Config/chassis_config.hpp"
#include "User/Control/pid.hpp"
#include "User/Device/GM6020.hpp"
#include "User/Device/M3508.hpp"

// 一个轮组在本周期的两路电流给定，单位为电机协议原始值。
struct WheelCurrent
{
    int16_t drive = 0;
    int16_t steer = 0;
};

class SwerveModule
{
public:
    // 初始化：配置必须比模块对象活得更久。
    explicit SwerveModule(const SwerveModuleConfig& module_config);

    // 仅在初始化时调用一次，绑定两台电机的反馈接收槽位。
    bool bindFeedbackMailboxes(
        BspCan& steering_bus,
        BspCan& drive_bus
    );

    // 将原始目标按实际舵向优化。反馈或标定无效时返回空目标。
    std::optional<SwerveWheelTarget> prepareTarget(
        SwerveWheelTarget raw_target, uint32_t now_ms);

    // 设置转向速度环参数。
    // 参数非法时保持原值；参数实际改变时复位速度 PID。
    bool setSteeringSpeedGains(float kp, float ki, float kd);
    bool setDriveSpeedGains(float kp, float ki, float kd);

    // 周期执行：读取反馈并更新有效帧的接收时间。
    void updateFeedback();

    // 用本拍目标计算电流给定。空目标会使相应闭环复位并返回零。
    // dt_s 单位为秒，now_ms 单位为毫秒。
    int16_t updateDriveControl(
        const std::optional<SwerveWheelTarget>& target, float dt_s, uint32_t now_ms);
    int16_t updateSteeringControl(
        const std::optional<SwerveWheelTarget>& target, float dt_s, uint32_t now_ms);

    // 驱动内环：目标与 M3508 反馈均为减速前转子 RPM。
    int16_t updateDriveSpeedControl(float target_rotor_rpm, float dt_s, uint32_t now_ms);

    // 直接执行转向速度控制，供内环和单电机调试使用。
    // target_rpm 使用电机原始反馈坐标，不乘安装方向。
    // 返回限幅后的电流给定 raw。
    int16_t updateSteeringSpeedControl(
        float target_rpm,
        float dt_s,
        uint32_t now_ms
    );

    // 复位闭环状态、目标和电机输出给定。
    void resetControl();

    // CAN 组帧前写入这一拍的给定。
    void setCurrents(WheelCurrent currents);

    // 配置与状态查询。
    const WheelPosition& position() const;

    // 在线表示收到过有效反馈，且最后一帧尚未超时。
    bool isSteeringOnline(uint32_t now_ms) const;
    bool isDriveOnline(uint32_t now_ms) const;
    bool isOnline(uint32_t now_ms) const;

    // 只读访问电机：查询反馈、创建控制帧和填写控制帧。
    // 电机状态由模块内部修改。
    const GM6020& steering() const;
    const M3508& drive() const;

    // 只读访问转向速度 PID，供参数查询和调试显示。
    const PID& steeringSpeedPid() const;
    const PID& driveSpeedPid() const;

private:
    // 内部反馈处理：解析成功后更新接收标志和时间戳。
    bool onSteeringFrame(const CanFrame& frame, uint32_t now_ms);
    bool onDriveFrame(const CanFrame& frame, uint32_t now_ms);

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

    // 外部配置：只引用，不复制或修改。
    const SwerveModuleConfig& config_;

    // 拥有的设备：一台转向电机、一台驱动电机。
    GM6020 steering_;
    M3508 drive_;

    // 接收连接：槽位由 CAN 对象拥有，本模块负责消费。
    CanRxSlot* steering_mailbox_ = nullptr;
    CanRxSlot* drive_mailbox_ = nullptr;

    // 拥有的控制器：驱动速度环、转向速度环、转向角度环。
    PID drive_speed_pid_{5.0f, 20.0f, 0.0f, 5000.0f};
    PID steering_speed_pid_{12.0f, 30.0f, 0.0f, 5000.0f};

    // 角度外环输出单位为 rad/s，初始限幅 ±1 rad/s。
    // 参数尚待实测。
    PID steering_angle_pid_{2.0f, 0.0f, 0.0f, 1.0f};

    // 反馈状态：控制使用的舵向，以及电机反馈接收情况。
    // current_angle_rad_ 已经过安装零位和方向修正。
    float current_angle_rad_ = 0.0f;

    bool steering_received_ = false;
    uint32_t steering_last_rx_ = 0;

    bool drive_received_ = false;
    uint32_t drive_last_rx_ = 0;

    // 保存上一次有效目标供停车保持；失能或舵向反馈无效时清空。
    std::optional<SwerveWheelTarget> target_;
};
