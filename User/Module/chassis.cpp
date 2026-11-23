#include "chassis.hpp"

#include "main.h"
#include "tim.h"

#include <cmath>

#if CHASSIS_SPEED_TUNING

#include "User/Debug/motor_speed_debug.hpp"

static_assert(
    chassis_config::SPEED_DEBUG_MODULE < 4,
    "Invalid debug module"
);

#endif

static constexpr bool STEERING_ON_CAN2 = false;

static BspCan& steeringBus()
{
    return STEERING_ON_CAN2 ? can2() : can1();
}

void Chassis::init()
{
    for (auto& module : modules_)
    {
        if (!module.bindFeedbackMailboxes(
                steeringBus(),
                can1()))
        {
            // 电机配置与 mailbox 配置不匹配。
            Error_Handler();
            return;
        }
    }
}

void Chassis::updateFeedback()
{
    for (auto& module : modules_)
    {
        module.updateFeedback();
    }
}

ChassisStatus Chassis::status() const
{
    return status_;
}

void Chassis::updateStatus(const ChassisCommand& command, bool command_fresh,
                           uint32_t now_ms, bool output_submitted)
{
    ChassisStatus next{};
    next.updated = true;
    next.updated_at_ms = now_ms;
    next.enabled_requested = command.enabled;
    next.command_fresh = command_fresh;
    next.mode = mode_;
    next.control_velocity = control_velocity_;
    next.output_submitted = output_submitted;

    for (uint32_t i = 0; i < 4; ++i)
    {
        next.steering_online[i] = modules_[i].isSteeringOnline(now_ms);
        next.drive_online[i] = modules_[i].isDriveOnline(now_ms);
    }

    status_ = next;
}

void Chassis::resetControl()
{
    // 恢复运行时重新建立闭环时间基准。
    control_time_ready_ = false;

    for (auto& module : modules_)
    {
        // 复位 PID、目标和电流给定，不发送 CAN。
        module.resetControl();
    }
}

static ChassisMode resolveMode(const ChassisCommand& command, bool command_fresh)
{
    const bool allowed = command_fresh && command.enabled;
#if CHASSIS_SPEED_TUNING
    const bool remote_allowed = allowed && command.mode == ChassisMode::Independent;
    // 每拍消费使能命令，遥控失效时这里会清除 VOFA 的运行请求。
    return motor_speed_debug::readEnabled(remote_allowed)
        ? ChassisMode::Independent : ChassisMode::NoForce;
#else
    if (!allowed || !std::isfinite(command.velocity.vx) ||
        !std::isfinite(command.velocity.vy))
    {
        return ChassisMode::NoForce;
    }

    switch (command.mode)
    {
    case ChassisMode::Independent:
        return std::isfinite(command.velocity.wz)
            ? ChassisMode::Independent : ChassisMode::NoForce;
    case ChassisMode::Spin:
        return std::isfinite(command.spin_speed_rad_s)
            ? ChassisMode::Spin : ChassisMode::NoForce;
    default:
        return ChassisMode::NoForce;
    }
#endif
}

Chassis::WheelTargets Chassis::solveWheelTargets(const ChassisVelocity& velocity) const
{
    WheelTargets raw_targets{};

    for (uint32_t i = 0; i < raw_targets.size(); ++i)
    {
        raw_targets[i] = solveSwerveWheel(
            velocity,
            modules_[i].position()
        );
    }

    return raw_targets;
}

Chassis::Currents Chassis::runControlCycle(const ChassisCommand& command, bool command_fresh,
                                          uint32_t now_ms)
{
    mode_ = resolveMode(command, command_fresh);

#if CHASSIS_SPEED_TUNING
    constexpr auto i = chassis_config::SPEED_DEBUG_MODULE;
    auto& wheel = modules_[i];
    motor_speed_debug::updateSpeedGains(wheel);
    debug_target_rpm_ = motor_speed_debug::readTargetRpm(
        mode_ == ChassisMode::Independent, command.debug_speed_stick);
#endif

    if (mode_ == ChassisMode::NoForce)
    {
        control_velocity_ = {};
        resetControl();
        return {};
    }

    Currents currents{};
#if CHASSIS_SPEED_TUNING
    // debug_target_rpm_ = 500;
    const float target_rpm = debug_target_rpm_;
    const float dt_s = controlDt();
    if constexpr (CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED)
    {
        currents[i].drive = wheel.updateDriveSpeedControl(target_rpm, dt_s, now_ms);
    }
    else
    {
        currents[i].steer = wheel.updateSteeringSpeedControl(target_rpm, dt_s, now_ms);
    }
#else
    control_velocity_ = command.velocity;
    if (mode_ == ChassisMode::Spin)
    {
        control_velocity_.wz = command.spin_speed_rad_s;
    }

    const auto raw_targets = solveWheelTargets(control_velocity_);
    std::array<std::optional<SwerveWheelTarget>, 4> targets{};
    for (uint32_t i = 0; i < targets.size(); ++i)
    {
        targets[i] = modules_[i].prepareTarget(raw_targets[i], now_ms);
    }

    const float dt_s = controlDt();
    for (uint32_t i = 0; i < currents.size(); ++i)
    {
        auto& wheel = modules_[i];
        currents[i].drive = wheel.updateDriveControl(targets[i], dt_s, now_ms);
        currents[i].steer = wheel.updateSteeringControl(targets[i], dt_s, now_ms);
    }
#endif
    return currents;
}

float Chassis::controlDt()
{
    constexpr float TIMER_TICK_HZ = 100000.0f;
    const uint32_t now_tick = __HAL_TIM_GET_COUNTER(&htim2);

    float dt_s = 0.0f;

    if (control_time_ready_)
    {
        dt_s = static_cast<float>(
            now_tick - last_control_tick_
        ) / TIMER_TICK_HZ;
    }

    last_control_tick_ = now_tick;
    control_time_ready_ = true;
    return dt_s;
}

bool Chassis::sendOutput(const Currents& currents)
{
    // 沿用当前配置：四个驱动电机同组，四个转向电机同组。
    auto drive_frame = modules_[0].drive().newFrame();
    auto steering_frame = modules_[0].steering().newFrame();

    bool packed = true;

    for (uint32_t i = 0; i < currents.size(); ++i)
    {
        auto& module = modules_[i];
        module.setCurrents(currents[i]);

        const bool drive_packed =
            module.drive().writeCommandTo(drive_frame);

        const bool steering_packed =
            module.steering().writeCommandTo(steering_frame);

        packed = packed && drive_packed && steering_packed;
    }

    // 两次发送分别执行，不能用短路表达式跳过第二次。
    const bool drive_submitted = can1().sendFrame(drive_frame);
    const bool steering_submitted =
        steeringBus().sendFrame(steering_frame);

    // 只表示打包及提交结果，不表示电机已收到。
    return packed && drive_submitted && steering_submitted;
}

#if CHASSIS_SPEED_TUNING

void Chassis::publishDebug(uint32_t now_ms, const Currents& currents) const
{
    const auto& tested =
        modules_[chassis_config::SPEED_DEBUG_MODULE];

    const auto& output = currents[chassis_config::SPEED_DEBUG_MODULE];
    const int16_t command_raw = CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_SPEED
        ? output.drive : output.steer;
    motor_speed_debug::publish(
        tested, now_ms,
        debug_target_rpm_,
        command_raw
    );
}

#endif
