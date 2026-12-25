#pragma once

#include <cstdint>
#include <limits>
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

struct SteeringControlResult
{
    float target_rpm;  // 本拍送入舵向速度内环的电机转速。
    int16_t current;   // 速度内环的电流给定。
};

class SwerveModule
{
public:
    // 初始化：配置必须比模块对象活得更久。
    explicit SwerveModule(const SwerveModuleConfig& module_config);

    // 仅在初始化时调用一次，绑定两台电机的反馈接收槽位。
    bool bindFeedbackMailboxes(
        ICanBus& steering_bus,
        ICanBus& drive_bus
    );

    // 将原始目标按实际舵向优化。反馈或标定无效时返回空目标。
    std::optional<SwerveWheelTarget> prepareTarget(
        SwerveWheelTarget raw_target, uint32_t now_ms);

    // 驻车锁死专用目标：驱动速度置 0，同时允许舵向在 lock_angle_rad 与 lock_angle_rad + π 之间就近旋转（≤90°）。
    std::optional<SwerveWheelTarget> prepareLockTarget(
        float lock_angle_rad, uint32_t now_ms);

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
    SteeringControlResult updateSteeringControl(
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

    // 驱动功率受限时将速度环积分幅值钳位到实际允许电流，抑制松杆迟滞。
    void clampDriveIntegral(int16_t limited_drive_current);

    // 复位闭环状态和上一次目标。
    void resetControl();

    // 配置与状态查询。
    const WheelPosition& position() const;

    // 在线表示收到过有效反馈，且最后一帧尚未超时。
    bool isSteeringOnline(uint32_t now_ms) const;
    bool isDriveOnline(uint32_t now_ms) const;
    // 用于区分最近一帧数据非法与单纯超时、尚未收到帧。
    bool steeringFeedbackInvalid() const { return steering_feedback_invalid_; }
    bool driveFeedbackInvalid() const { return drive_feedback_invalid_; }
    uint32_t driveLastFeedbackMs() const { return drive_last_rx_; }
    bool isOnline(uint32_t now_ms) const;
    std::optional<WheelMotion> measuredMotion(uint32_t now_ms) const;

    // 只读访问电机：查询反馈、创建控制帧和填写控制帧。
    // 电机状态由模块内部修改。
    const GM6020& steering() const;
    const M3508& drive() const;

    // 只读访问转向速度 PID，供参数查询和调试显示。
    float steeringAngleRad() const { return current_angle_rad_; }
    std::optional<float> steeringTargetAngleRad() const { return last_target_angle_rad_; }
    const PID& steeringAnglePid() const { return steering_angle_pid_; }
    bool setSteeringAngleGains(float kp, float ki, float kd);
    const PID& steeringSpeedPid() const;
    const PID& driveSpeedPid() const;

private:
    // 由底盘任务消费邮箱后调用，沿用接收中断记录的时间戳。
    void updateSteeringFeedback(const CanRxFrame& rx);
    void updateDriveFeedback(const CanRxFrame& rx);

    // 舵轮坐标：输入角度 rad，输出角速度 rad/s。
    float steeringAngleLoop(
        float target_angle_rad,
        float feedback_angle_rad,
        float dt_s
    );

    // 外部配置：只引用，不复制或修改。
    const SwerveModuleConfig& config_;

    // 拥有的设备：一台转向电机、一台驱动电机。
    GM6020 steering_;
    M3508 drive_;

    // 接收邮箱：按值由本模块持有，初始化时向 CAN 总线注册接收路由。
    CanMailbox steering_rx_{};
    CanMailbox drive_rx_{};
    bool mailboxes_bound_ = false;

    // 拥有的控制器：驱动速度环、转向速度环、转向角度环（由各轮 SwerveModuleConfig 独立初始化）。
    PID drive_speed_pid_;
    PID steering_speed_pid_;
    PID steering_angle_pid_;

    // 反馈状态：控制使用的舵向，以及电机反馈接收情况。
    // 最近有效舵向帧换算的角度；还没有可用角度时为 NaN。时效另查 isSteeringOnline()。
    float current_angle_rad_ = std::numeric_limits<float>::quiet_NaN();

    bool steering_received_ = false;
    bool steering_feedback_invalid_ = false;
    uint32_t steering_last_rx_ = 0;

    bool drive_received_ = false;
    bool drive_feedback_invalid_ = false;
    uint32_t drive_last_rx_ = 0;

    // 停车保持上次目标舵角；失能或舵向反馈无效时清空。
    std::optional<float> last_target_angle_rad_;
};
