#include "SwerveModule.hpp"

#include <cmath>
#include <algorithm>
#include "stm32f4xx_hal.h"

SwerveModule::SwerveModule(const SwerveModuleConfig& module_config)
    : config(module_config),
      steering_(module_config.steering_id),
      drive_(module_config.drive_id)
{
}

const WheelPosition& SwerveModule::position() const
{
    return config.position;
}

const M3508& SwerveModule::drive() const
{
    return drive_;
}

const GM6020& SwerveModule::steering() const
{
    return steering_;
}

bool SwerveModule::onSteeringFrame(
    const CanFrame& frame,
    uint32_t now_ms)
{
    if (!steering_.onFrame(frame))
    {
        return false;
    }

    steering_received = true;
    steering_last_rx = now_ms;
    return true;
}

bool SwerveModule::onDriveFrame(
    const CanFrame& frame,
    uint32_t now_ms)
{
    if (!drive_.onFrame(frame))
    {
        return false;
    }

    drive_received = true;
    drive_last_rx = now_ms;
    return true;
}

bool SwerveModule::isOnline(uint32_t now_ms) const
{
    return steering_received && drive_received &&
           (now_ms - steering_last_rx <
            chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS) &&
           (now_ms - drive_last_rx <
            chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS);
}

void SwerveModule::resetTarget()
{
    target = {};
    target_ready = false;
}

void SwerveModule::resetControl()
{
    drive_speed_pid.reset();
    steering_angle_pid.reset();
    steering_speed_pid.reset();

    resetTarget();

    drive_.setCurrentRaw(0);
    steering_.setCurrentRaw(0);
    steering_.setVoltageRaw(0);
}

void SwerveModule::setTarget(SwerveWheelTarget raw_target)
{
    // 没有反馈或反馈已经超时，不能使用它进行目标优化。
    const bool steering_online =
        steering_received &&
        (HAL_GetTick() - steering_last_rx <
         chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS);

    // 这里只检查参数范围，不代表已经完成实物标定。
    const bool calibration_valid =
        config.steering_zero_raw < 8192 &&
        (config.steering_direction == 1 ||
         config.steering_direction == -1);

    if (!steering_online || !calibration_valid)
    {
        resetTarget();
        return;
    }

    constexpr float RAD_PER_COUNT =
        2.0f * 3.14159265358979323846f / 8192.0f;

    // 先转成有符号整数，再计算编码器与零位的差。
    const int32_t delta =
        static_cast<int32_t>(steering_.feedback().angle_raw) -
        static_cast<int32_t>(config.steering_zero_raw);

    current_angle_rad = wrapAngleRad(
        static_cast<float>(config.steering_direction) *
        static_cast<float>(delta) * RAD_PER_COUNT
    );

    // 首次使能，或反馈恢复后，用当前角度初始化保持目标。
    if (!target_ready)
    {
        target = {0.0f, current_angle_rad};
        target_ready = true;
    }

    // 使用上一次目标角度进行停车保持，再覆盖为本周期目标。
    target = optimizeSwerveTarget(
        raw_target,
        current_angle_rad,
        target.angle_rad,
        chassis_config::WHEEL_STOP_SPEED_MPS
    );
}

void SwerveModule::updateDriveControl(float dt_s, uint32_t now_ms)
{
    const bool drive_online =
        drive_received &&
        (now_ms - drive_last_rx <
         chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS);

    // 优化后的驱动目标需要本模块的转向反馈有效。
    const bool drive_target_valid =
        target_ready &&
        (now_ms - steering_last_rx <
         chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS) &&
        (config.drive_direction == 1 ||
         config.drive_direction == -1);

    // 编译期计算换算系数；轮径未配置时不进行除法。
    constexpr float MPS_TO_MOTOR_RPM =
        (chassis_config::WHEEL_RADIUS_M > 0.0f &&
         chassis_config::DRIVE_GEAR_RATIO > 0.0f)
        ? (60.0f * chassis_config::DRIVE_GEAR_RATIO /
           (2.0f * 3.14159265358979323846f *
            chassis_config::WHEEL_RADIUS_M))
        : 0.0f;

    if (drive_online && drive_target_valid && MPS_TO_MOTOR_RPM > 0.0f)
    {
        const float target_rpm =
            target.speed_mps * MPS_TO_MOTOR_RPM *
            static_cast<float>(config.drive_direction);

        const float current = drive_speed_pid.update(
            target_rpm,
            static_cast<float>(drive_.feedback().speed_rpm),
            dt_s
        );
        drive_.setCurrentRaw(static_cast<int16_t>(current));
    }
    else
    {
        drive_speed_pid.reset();
        drive_.setCurrentRaw(0);
    }
}

float SwerveModule::steeringAngleLoop(
    float target_angle_rad,
    float feedback_angle_rad,
    float dt_s)
{
    // 跨越 ±π 时，始终使用最短角度误差。
    const float angle_error_rad = wrapAngleRad(
        target_angle_rad - feedback_angle_rad
    );

    // 沿用原有角度环算法，输出单位为 rad/s。
    return steering_angle_pid.update(
        angle_error_rad,
        0.0f,
        dt_s
    );
}

float SwerveModule::steeringSpeedLoop(
    float target_rpm,
    float feedback_rpm,
    float dt_s)
{
    return steering_speed_pid.update(
        target_rpm,
        feedback_rpm,
        dt_s
    );
}

int16_t SwerveModule::updateSteeringSpeedControl(
    float target_rpm,
    float dt_s,
    uint32_t now_ms)
{
    const bool steering_online =
        steering_received &&
        (now_ms - steering_last_rx <
         chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS);

    if (!steering_online ||
        !std::isfinite(target_rpm) ||
        !std::isfinite(dt_s) ||
        dt_s <= 0.0f)
    {
        steering_angle_pid.reset();
        steering_speed_pid.reset();
        steering_.setCurrentRaw(0);
        return 0;
    }

    const float current_raw = steeringSpeedLoop(
        target_rpm,
        static_cast<float>(steering_.feedback().speed_rpm),
        dt_s
    );

    // 最终输出限制在电机类支持的电流指令范围内。
    // PID 自身的输出限幅仍然保留。
    const int16_t command = static_cast<int16_t>(
        std::clamp(current_raw, -16384.0f, 16384.0f)
    );

    steering_.setCurrentRaw(command);
    return command;
}

void SwerveModule::updateSteeringControl(
    float dt_s,
    uint32_t now_ms)
{
    const bool steering_online =
        steering_received &&
        (now_ms - steering_last_rx <
         chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS);

    // 先检查角度控制所需的反馈和目标。
    if (!steering_online ||
        !target_ready ||
        !std::isfinite(target.angle_rad) ||
        !std::isfinite(current_angle_rad))
    {
        steering_angle_pid.reset();
        steering_speed_pid.reset();
        steering_.setCurrentRaw(0);
        return;
    }

    // 角度外环：得到舵轮坐标下的目标角速度。
    const float target_omega_rad_s = steeringAngleLoop(
        target.angle_rad,
        current_angle_rad,
        dt_s
    );

    constexpr float RAD_S_TO_RPM =
        60.0f / (2.0f * 3.14159265358979323846f);

    // 换算成电机坐标下的 RPM。
    const float target_rpm =
        target_omega_rad_s *
        RAD_S_TO_RPM *
        static_cast<float>(config.steering_direction);

    // 通过公共速度控制入口执行内环。
    (void)updateSteeringSpeedControl(
        target_rpm,
        dt_s,
        now_ms
    );
}

bool SwerveModule::bindFeedbackMailboxes(
    BspCan& steering_bus,
    BspCan& drive_bus)
{
    if (steering_mailbox_ != nullptr ||
        drive_mailbox_ != nullptr)
    {
        return false;
    }

    if (config.steering_id < 1 || config.steering_id > 7 ||
        config.drive_id < 1 || config.drive_id > 8)
    {
        return false;
    }

    // 与当前两种电机的反馈 ID 规则一致。
    CanRxSlot* steering_rx =
        steering_bus.mailbox(0x204u + config.steering_id);

    CanRxSlot* drive_rx =
        drive_bus.mailbox(0x200u + config.drive_id);

    if (steering_rx == nullptr || drive_rx == nullptr)
    {
        return false;
    }

    steering_mailbox_ = steering_rx;
    drive_mailbox_ = drive_rx;

    return true;
}

void SwerveModule::updateFeedback()
{
    CanRxFrame rx{};

    if (steering_mailbox_ != nullptr)
    {
        for (uint32_t i = 0;
             i < CanRxSlot::CAPACITY &&
             steering_mailbox_->dequeue(rx);
             ++i)
        {
            onSteeringFrame(rx.frame, rx.received_at_ms);
        }
    }

    if (drive_mailbox_ != nullptr)
    {
        for (uint32_t i = 0;
             i < CanRxSlot::CAPACITY &&
             drive_mailbox_->dequeue(rx);
             ++i)
        {
            onDriveFrame(rx.frame, rx.received_at_ms);
        }
    }
}

PID& SwerveModule::steeringSpeedPid()
{
    return steering_speed_pid;
}

const PID& SwerveModule::steeringSpeedPid() const
{
    return steering_speed_pid;
}
