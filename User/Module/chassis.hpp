#pragma once

#include <array>
#include <cstdint>

#include "User/Config/chassis_config.hpp"
#include "User/Control/ramp.hpp"
#include "User/Module/SwerveModule.hpp"
#include "User/Module/chassis_command.hpp"
#include "User/Module/gimbal_yaw_sample.hpp"
#include "User/Module/heading_sample.hpp"
#include "User/Module/motor_safety.hpp"
#include "User/Platform/delta_timer.hpp"

// 单拍底盘控制的全部外部只读输入：将控制意图与外部传感/电源反馈解耦。
struct ChassisCycleInput
{
    ChassisCommand command{};
    bool command_fresh = false;
    uint32_t now_ms = 0U;
    uint32_t now_tick = 0U;
    HeadingSample heading{};
    GimbalYawSample gimbal_yaw{};
    power_limiter::PowerInput power{};
    // 复用本拍里程计输入，缺失时禁止新进入 X 形锁轮。
    std::optional<BodyVelocityEstimate> wheel_estimate{};
};

// 底盘对外提供的状态快照。
struct ChassisStatus
{
    // 快照是否已更新过，以及最近一次更新时间。
    bool updated = false;
    uint32_t updated_at_ms = 0;

    // 外部请求。
    bool enabled_requested = false;

    // 最近接收的请求是否仍在有效期内，不代表允许执行。
    bool command_fresh = false;

    // 本周期控制实际采用的模式。
    ChassisMode mode = ChassisMode::NoForce;

    // 模式处理后的整车目标速度，不是实际运动反馈。
    ChassisVelocity control_velocity{};

    // 本拍的打包及本机 CAN 邮箱提交结果。
    ChassisOutputResult output{};
    // 从底盘对象初始化起，分别累计本机提交失败次数。旧帧积压单独参与连续异常判定。
    uint32_t drive_submit_failures = 0;
    uint32_t steering_submit_failures = 0;
    MotorTxStatus drive_tx{};
    MotorTxStatus steering_tx{};
    bool tx_fault = false;
    uint32_t tx_fault_count = 0;

    // 模块顺序：左前、右前、右后、左后。
    bool all_motors_online = false;
    bool over_temperature = false;
    bool steering_online[4]{};
    bool drive_online[4]{};
    bool steering_feedback_invalid[4]{};
    bool drive_feedback_invalid[4]{};
    uint8_t steering_temp_c[4]{};
    uint8_t drive_temp_c[4]{};

    // 本拍驱动功率限制与扩展模式状态快照（情况 A：仅 4 台驱动电机计入底盘功率检测）。
    float available_power_w = 0.0f;
    float predicted_raw_power_w = 0.0f;
    float predicted_power_w = 0.0f;
    float drive_power_scale = 1.0f;
    bool power_limited = false;
    bool x_lock_engaged = false;
    bool heading_locked = false;
    float locked_yaw_rad = 0.0f;
    float heading_yaw_error_rad = 0.0f;
    float wheel_desat_scale = 1.0f;
    SpinReference spin_reference = SpinReference::EntryYaw;
    float spin_ref_vx_mps = 0.0f;
    float spin_ref_vy_mps = 0.0f;
    float spin_ref_yaw_rad = 0.0f;
    float spin_yaw_comp_time_s = chassis_config::spin::YAW_COMP_TIME_S;
};

// 四轮舵向理论解算角、实测角与最短角误差快照（顺序：0 左前、1 右前、2 右后、3 左后；无效/未使能为 NaN）。
struct SteeringAnglesSnapshot
{
    std::array<float, 4> target_rad{};
    std::array<float, 4> measured_rad{};
    std::array<float, 4> error_rad{};
};

class Chassis
{
public:
    // 顺序：左前、右前、右后、左后；固定大小，不动态分配。
    using WheelTargets = std::array<SwerveWheelTarget, 4>;
    using Currents = std::array<WheelCurrent, 4>;

    // 通过构造函数显式注入依赖：转向总线、驱动总线和四轮配置（配置须比底盘对象活得更久）。
    Chassis(ICanBus& steering_bus,
            ICanBus& drive_bus,
            const std::array<SwerveModuleConfig, 4>& module_configs);

    // 初始化：绑定各舵轮模块的反馈接收槽位。失败返回 false，由调用方决定错误处理。
    [[nodiscard]] bool init();

    // 读取并更新电机反馈。
    void updateFeedback();

    // 执行本周期底盘控制流程，返回四组电流给定。
    Currents runControlCycle(const ChassisCycleInput& input);

    // 将传入的四组给定打包并提交到 CAN。
    ChassisOutputResult sendOutput(const Currents& currents, uint32_t now_ms);

    // 汇总本周期状态，不发送控制或调试数据。
    void updateStatus(const ChassisCommand& command, bool command_fresh,
                      uint32_t now_ms, ChassisOutputResult output);

    // 在 updateStatus() 后取得本周期状态副本。
    // 跨任务使用时，由所属任务通过队列发布。
    ChassisStatus status() const;
    std::optional<BodyVelocityEstimate> measuredVelocityEstimate(uint32_t now_ms) const;
    std::optional<ChassisVelocity> measuredVelocity(uint32_t now_ms) const;
    SteeringAnglesSnapshot steeringAngles(uint32_t now_ms) const;
    float maxSteeringErrorRad(uint32_t now_ms) const;

    // 在线调整直线航向保持外环 PID 增益（仅接受有限非负值，参数变化时自动复位该环状态）。
    bool setHeadingHoldGains(float kp, float ki, float kd);
    const PID& headingHoldPid() const;
    // 允许在静止状态下也保持航向锁（默认 false 仅行进间锁存，true 用于原地抗扰与角度阶跃调参）。
    void setHeadingHoldStationary(bool enabled);
    // 若当前已锁存航向，则将目标航向角平移 delta_rad（单位 rad，单次限幅 ±π）；未锁存时返回 false。
    bool nudgeLockedHeading(float delta_rad);

    // 在线调整小陀螺航向相位滞后前馈时间（仅接受有限非负值，上限 MAX_YAW_COMP_TIME_S）。
    bool setSpinYawCompTime(float comp_time_s);
    float spinYawCompTime() const;
    // 设置/重锚小陀螺 WorldYaw 参考系零点（rad）；当前正处于 Spin+WorldYaw 时自动旋转 ref_velocity_ 保持无跳变。
    bool anchorSpinWorldYaw(float yaw_rad);
    float spinWorldYaw() const;

private:
    WheelTargets solveWheelTargets(const ChassisVelocity& velocity, float& desat_scale) const;
    std::array<std::optional<SwerveWheelTarget>, 4> prepareWheelTargets(
        bool x_lock_active, uint32_t now_ms);
    float activeSpinReferenceYaw() const;

    // 清零斜坡、模式内部状态与四轮闭环（不重置计时基准与入陀螺参考角）。
    void clearMotionStates();

    // 复位控制器、目标和计时基准。
    void resetControl();

    void handleModeTransition(
        ChassisMode previous_mode,
        const ChassisCycleInput& input);
    void updateSpinVelocity(const ChassisCycleInput& input, float dt_s);
    void updateFollowGimbalVelocity(const ChassisCycleInput& input, float dt_s);
    void updateIndependentVelocity(const ChassisCycleInput& input, float dt_s);
    bool updateXLockState(const ChassisCycleInput& input, float dt_s);

    // 外部依赖：由装配层/任务通过构造函数注入。
    ICanBus& steering_bus_;
    ICanBus& drive_bus_;

    // 拥有的对象：四个舵轮模块。
    // 顺序固定为左前、右前、右后、左后。
    SwerveModule modules_[4];

    // 模式参考系状态与外环控制器。
    float entry_yaw_rad_{};
    float spin_world_yaw_rad_{};
    SpinReference active_spin_reference_ = SpinReference::EntryYaw;
    float spin_yaw_comp_time_s_ = chassis_config::spin::YAW_COMP_TIME_S;
    float last_wheel_desat_scale_ = 1.0f;
    ramp::Vec2 ref_velocity_{};
    float spin_phase_rad_{};
    float locked_yaw_rad_{};
    float heading_yaw_error_rad_{};
    bool spin_blocked_{};
    MotorThermalGuard thermal_guard_{};
    MotorOutputGuard output_guard_{};
    bool heading_locked_{};
    bool heading_hold_stationary_ = false;
    bool x_lock_engaged_{};
    uint32_t low_speed_cycles_ = 0;
    ChassisMode mode_ = ChassisMode::NoForce;
    ChassisVelocity control_velocity_{};
    PID follow_yaw_pid_{chassis_config::follow::YAW_PID};
    PID heading_hold_pid_{chassis_config::heading_hold::YAW_PID};

    // 控制计时：用于计算电机闭环的实际时间间隔。
    platform::TickDeltaTimer control_timer_{chassis_config::timing::CONTROL_INTERVAL_TIMEOUT_MS};

    // 在每次实际提交后更新，发布状态和复位 PID 时都保留累计值。
    uint32_t drive_submit_failures_ = 0;
    uint32_t steering_submit_failures_ = 0;

    // 最近一拍驱动功率限制结果。
    power_limiter::PowerLimitResult last_power_result_{};

    // 对外快照：由 updateStatus() 汇总更新。
    ChassisStatus status_{};
};
