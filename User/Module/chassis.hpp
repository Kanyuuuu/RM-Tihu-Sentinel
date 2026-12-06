#pragma once

#include <array>
#include <cstdint>

#include "User/Config/chassis_build.hpp"
#include "User/Config/chassis_config.hpp"
#include "User/Module/SwerveModule.hpp"
#include "User/Module/chassis_command.hpp"
#include "User/Module/heading_sample.hpp"

// 本次输出的打包结果，以及两张 CAN 帧各自的提交结果。
struct ChassisOutputResult
{
    bool frames_packed = false;
    bool drive_submitted = false;
    bool steering_submitted = false;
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
    // 从底盘对象初始化起，分别累计 sendFrame() 返回 false 的次数。
    uint32_t drive_submit_failures = 0;
    uint32_t steering_submit_failures = 0;

    // 模块顺序：左前、右前、右后、左后。
    bool steering_online[4]{};
    bool drive_online[4]{};
};

class Chassis
{
public:
    // 顺序：左前、右前、右后、左后；固定大小，不动态分配。
    using WheelTargets = std::array<SwerveWheelTarget, 4>;
    using Currents = std::array<WheelCurrent, 4>;

    // 初始化：绑定各舵轮模块的反馈接收槽位。
    void init();

    // 读取并更新电机反馈。
    void updateFeedback();

    // 执行编译时选定的控制流程，返回本周期四组电流给定。
    Currents runControlCycle(const ChassisCommand& command, bool command_fresh, uint32_t now_ms,
                               const HeadingSample& heading = {});

    // 将传入的四组给定打包并提交到 CAN。
    ChassisOutputResult sendOutput(const Currents& currents);

    // 汇总本周期状态，不发送控制或调试数据。
    void updateStatus(const ChassisCommand& command, bool command_fresh,
                      uint32_t now_ms, ChassisOutputResult output);

    // 在 updateStatus() 后取得本周期状态副本。
    // 跨任务使用时，由所属任务通过队列发布。
    ChassisStatus status() const;
    std::optional<ChassisVelocity> measuredVelocity(uint32_t now_ms) const;

private:
#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_NORMAL
    Currents runChassisControl(const ChassisCommand& command, bool command_fresh, uint32_t now_ms,
                               const HeadingSample& heading);
#endif
    WheelTargets solveWheelTargets(const ChassisVelocity& velocity) const;

    // 返回 TIM2 实测的闭环间隔（秒）。首次使能或间隔达到超时阈值时返回 0。
    float controlDt();

    // 复位控制器、目标和计时基准。
    void resetControl();

    // 拥有的对象：四个舵轮模块。
    // 顺序固定为左前、右前、右后、左后。
    SwerveModule modules_[4] = {
        SwerveModule{chassis_config::modules::MODULES[0]},
        SwerveModule{chassis_config::modules::MODULES[1]},
        SwerveModule{chassis_config::modules::MODULES[2]},
        SwerveModule{chassis_config::modules::MODULES[3]}
    };

    // 本拍控制采用的模式和整车速度。
#if CHASSIS_CONTROL_MODE == CHASSIS_MODE_NORMAL
    float entry_yaw_rad_{};
    bool spin_blocked_{};
#endif
    ChassisMode mode_ = ChassisMode::NoForce;
    ChassisVelocity control_velocity_{};

    // 控制计时：用于计算电机闭环的实际时间间隔。
    uint32_t last_control_tick_ = 0;
    bool control_time_ready_ = false;

    // 在每次实际提交后更新，发布状态和复位 PID 时都保留累计值。
    uint32_t drive_submit_failures_ = 0;
    uint32_t steering_submit_failures_ = 0;

    // 对外快照：由 updateStatus() 汇总更新。
    ChassisStatus status_{};
};
