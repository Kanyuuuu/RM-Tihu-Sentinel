#include "SwerveModule.hpp"

#include <cmath>
#include <numbers>
#include <algorithm>

SwerveModule::SwerveModule(const SwerveModuleConfig& module_config)
    : config_(module_config),
      steering_(module_config.steering_id),
      drive_(module_config.drive_id),
      drive_speed_pid_(module_config.drive_speed_pid),
      steering_speed_pid_(module_config.steering_speed_pid),
      steering_angle_pid_(module_config.steering_angle_pid)
{
}

const WheelPosition& SwerveModule::position() const
{
    return config_.position;
}

const M3508& SwerveModule::drive() const
{
    return drive_;
}

const GM6020& SwerveModule::steering() const
{
    return steering_;
}

void SwerveModule::updateSteeringFeedback(const CanRxFrame& rx)
{
    if (!steering_.parseFeedbackFrame(rx.frame))
    {
        steering_feedback_invalid_ = true;
        current_angle_rad_ = std::numeric_limits<float>::quiet_NaN();
        return;
    }

    constexpr int32_t COUNTS_PER_TURN = 8192;
    constexpr float RAD_PER_COUNT = 2.0f * std::numbers::pi_v<float> / COUNTS_PER_TURN;
    const int32_t angle_raw = steering_.feedback().angle_raw;
    const bool angle_valid = angle_raw < COUNTS_PER_TURN &&
        config_.steering_zero_raw < COUNTS_PER_TURN &&
        (config_.steering_direction == 1 || config_.steering_direction == -1);

    steering_feedback_invalid_ = !angle_valid;
    if (!angle_valid)
    {
        current_angle_rad_ = std::numeric_limits<float>::quiet_NaN();
        return;
    }

    const int32_t delta = angle_raw - config_.steering_zero_raw;
    current_angle_rad_ = wrapAngleRad(delta * RAD_PER_COUNT * config_.steering_direction);
    steering_received_ = true;
    steering_last_rx_ = rx.received_at_ms;
}

void SwerveModule::updateDriveFeedback(const CanRxFrame& rx)
{
    drive_feedback_invalid_ = !drive_.parseFeedbackFrame(rx.frame);
    if (drive_feedback_invalid_)
    {
        return;
    }

    drive_received_ = true;
    drive_last_rx_ = rx.received_at_ms;
}

bool SwerveModule::isSteeringOnline(uint32_t now_ms) const
{
    return steering_received_ && !steering_feedback_invalid_ &&
           (now_ms - steering_last_rx_ <
            chassis_config::timing::MOTOR_FEEDBACK_TIMEOUT_MS);
}

bool SwerveModule::isDriveOnline(uint32_t now_ms) const
{
    return drive_received_ && !drive_feedback_invalid_ &&
           (now_ms - drive_last_rx_ <
            chassis_config::timing::MOTOR_FEEDBACK_TIMEOUT_MS);
}

bool SwerveModule::isOnline(uint32_t now_ms) const
{
    return isSteeringOnline(now_ms) && isDriveOnline(now_ms);
}

void SwerveModule::clampDriveIntegral(int16_t limited_drive_current)
{
    drive_speed_pid_.clampIntegral(std::fabs(static_cast<float>(limited_drive_current)));
}

void SwerveModule::resetControl()
{
    drive_speed_pid_.reset();
    steering_angle_pid_.reset();
    steering_speed_pid_.reset();

    last_target_angle_rad_.reset();
}

std::optional<SwerveWheelTarget> SwerveModule::prepareTarget(
    SwerveWheelTarget raw_target, uint32_t now_ms)
{
    if (!isSteeringOnline(now_ms) || !std::isfinite(current_angle_rad_))
    {
        last_target_angle_rad_.reset();
        return std::nullopt;
    }

    // 首次使能或反馈恢复后，从实际舵角开始保持。
    const float hold_angle_rad = last_target_angle_rad_.value_or(current_angle_rad_);
    const auto optimized_target = optimizeSwerveTarget(
        raw_target,
        current_angle_rad_,
        hold_angle_rad,
        chassis_config::control::WHEEL_STOP_SPEED_MPS,
        chassis_config::control::STEERING_FLIP_HYSTERESIS_RAD
    );
    last_target_angle_rad_ = optimized_target.angle_rad;
    return optimized_target;
}

std::optional<SwerveWheelTarget> SwerveModule::prepareLockTarget(
    float lock_angle_rad, uint32_t now_ms)
{
    if (!isSteeringOnline(now_ms) ||
        !std::isfinite(current_angle_rad_) ||
        !std::isfinite(lock_angle_rad))
    {
        last_target_angle_rad_.reset();
        return std::nullopt;
    }

    // 零速驻车时，朝 lock_angle_rad 与朝 lock_angle_rad + π 物理等价；
    // 复用 optimizeSwerveTarget 的就近选向与滞回逻辑（传入虚拟非零速），保证最多转 90° 且不在边界抖动。
    const float hold_angle_rad = last_target_angle_rad_.value_or(current_angle_rad_);
    const auto optimized = optimizeSwerveTarget(
        SwerveWheelTarget{.speed_mps = 1.0f, .angle_rad = lock_angle_rad},
        current_angle_rad_,
        hold_angle_rad,
        0.0f,
        chassis_config::control::STEERING_FLIP_HYSTERESIS_RAD
    );

    const SwerveWheelTarget lock_target{
        .speed_mps = 0.0f,
        .angle_rad = optimized.angle_rad
    };
    last_target_angle_rad_ = lock_target.angle_rad;
    return lock_target;
}

int16_t SwerveModule::updateDriveControl(
    const std::optional<SwerveWheelTarget>& target, float dt_s, uint32_t now_ms)
{
    // 编译期计算换算系数；轮径未配置时不进行除法。
    constexpr float MPS_TO_MOTOR_RPM =
        (chassis_config::geometry::WHEEL_RADIUS_M > 0.0f &&
         chassis_config::geometry::DRIVE_GEAR_RATIO > 0.0f)
        ? (60.0f * chassis_config::geometry::DRIVE_GEAR_RATIO /
           (2.0f * std::numbers::pi_v<float> *
            chassis_config::geometry::WHEEL_RADIUS_M))
        : 0.0f;

    if (!target || !isSteeringOnline(now_ms) || !std::isfinite(current_angle_rad_) ||
        !std::isfinite(target->angle_rad) || MPS_TO_MOTOR_RPM <= 0.0f ||
        (config_.drive_direction != 1 && config_.drive_direction != -1))
    {
        drive_speed_pid_.reset();
        return 0;
    }

    const float angle_error_rad = wrapAngleRad(target->angle_rad - current_angle_rad_);
    const float cos_err = std::clamp(std::cos(angle_error_rad), 0.0f, 1.0f);
    float alignment = cos_err;
    for (uint8_t p = 1; p < chassis_config::control::DRIVE_ALIGNMENT_COS_POWER; ++p)
    {
        alignment *= cos_err;
    }
    const float drive_speed_mps = target->speed_mps * alignment;
    const float target_rpm = drive_speed_mps * MPS_TO_MOTOR_RPM *
                             static_cast<float>(config_.drive_direction);
    return updateDriveSpeedControl(target_rpm, dt_s, now_ms);
}

int16_t SwerveModule::updateDriveSpeedControl(
    float target_rotor_rpm, float dt_s, uint32_t now_ms)
{
    if (!isDriveOnline(now_ms) || !std::isfinite(target_rotor_rpm) ||
        !std::isfinite(dt_s) || dt_s <= 0.0f)
    {
        drive_speed_pid_.reset();
        return 0;
    }

    const float feedback_rpm = static_cast<float>(drive_.feedback().speed_rpm);
    const float current = drive_speed_pid_.update(target_rotor_rpm, feedback_rpm, dt_s);
    return static_cast<int16_t>(std::clamp(current, -16384.0f, 16384.0f));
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

    constexpr float rpm_to_rad_s = 2.0f * std::numbers::pi_v<float> / 60.0f;
    const float feedback_rad_s =
        steering_.feedback().speed_rpm * rpm_to_rad_s * config_.steering_direction;
    return steering_angle_pid_.updateWithFeedbackRate(angle_error_rad, feedback_rad_s, dt_s);
}

int16_t SwerveModule::updateSteeringSpeedControl(
    float target_rpm,
    float dt_s,
    uint32_t now_ms)
{
    if (!isSteeringOnline(now_ms) ||
        !std::isfinite(target_rpm) ||
        !std::isfinite(dt_s) ||
        dt_s <= 0.0f)
    {
        steering_angle_pid_.reset();
        steering_speed_pid_.reset();
        return 0;
    }

    const float feedback_rpm = static_cast<float>(steering_.feedback().speed_rpm);
    const float current_raw = steering_speed_pid_.update(target_rpm, feedback_rpm, dt_s);

    // 最终输出限制在电机类支持的电流指令范围内。
    // PID 自身的输出限幅仍然保留。
    return static_cast<int16_t>(
        std::clamp(current_raw, -16384.0f, 16384.0f)
    );
}

SteeringControlResult SwerveModule::updateSteeringControl(
    const std::optional<SwerveWheelTarget>& target, float dt_s, uint32_t now_ms)
{
    // 先检查角度控制所需的反馈和目标。
    if (!target || !isSteeringOnline(now_ms) ||
        !std::isfinite(target->angle_rad) ||
        !std::isfinite(current_angle_rad_))
    {
        steering_angle_pid_.reset();
        steering_speed_pid_.reset();
        return {};
    }

    // 角度外环：得到舵轮坐标下的目标角速度。
    const float target_omega_rad_s = steeringAngleLoop(
        target->angle_rad,
        current_angle_rad_,
        dt_s
    );

    constexpr float RAD_S_TO_RPM =
        60.0f / (2.0f * std::numbers::pi_v<float>);

    // 换算成电机坐标下的 RPM。
    const float target_rpm =
        target_omega_rad_s *
        RAD_S_TO_RPM *
        static_cast<float>(config_.steering_direction);

    // 通过公共速度控制入口执行内环。
    const int16_t current = updateSteeringSpeedControl(target_rpm, dt_s, now_ms);
    return {target_rpm, current};
}

bool SwerveModule::bindFeedbackMailboxes(
    ICanBus& steering_bus,
    ICanBus& drive_bus)
{
    if (mailboxes_bound_)
    {
        return false;
    }

    if (!steering_.hasValidId() || !drive_.hasValidId())
    {
        return false;
    }

    if (!steering_bus.subscribe(steering_.feedbackId(), steering_rx_) ||
        !drive_bus.subscribe(drive_.feedbackId(), drive_rx_))
    {
        return false;
    }

    mailboxes_bound_ = true;
    return true;
}

void SwerveModule::updateFeedback()
{
    CanRxFrame rx{};

    if (steering_rx_.take(rx))
    {
        updateSteeringFeedback(rx);
    }

    if (drive_rx_.take(rx))
    {
        updateDriveFeedback(rx);
    }
}

static bool setPidGains(
    PID& pid,
    float kp,
    float ki,
    float kd)
{
    // 只接受有限的非负增益。
    if (!std::isfinite(kp) ||
        !std::isfinite(ki) ||
        !std::isfinite(kd) ||
        kp < 0.0f ||
        ki < 0.0f ||
        kd < 0.0f)
    {
        return false;
    }

    // 重复设置相同参数，不清除积分等运行状态。
    if (kp == pid.kp &&
        ki == pid.ki &&
        kd == pid.kd)
    {
        return true;
    }

    pid.kp = kp;
    pid.ki = ki;
    pid.kd = kd;

    // 参数实际改变后，由模块自己复位控制器。
    pid.reset();

    return true;
}

bool SwerveModule::setSteeringAngleGains(float kp, float ki, float kd)
{
    return setPidGains(steering_angle_pid_, kp, ki, kd);
}

bool SwerveModule::setSteeringSpeedGains(float kp, float ki, float kd)
{
    return setPidGains(steering_speed_pid_, kp, ki, kd);
}

bool SwerveModule::setDriveSpeedGains(float kp, float ki, float kd)
{
    return setPidGains(drive_speed_pid_, kp, ki, kd);
}

const PID& SwerveModule::driveSpeedPid() const
{
    return drive_speed_pid_;
}

const PID& SwerveModule::steeringSpeedPid() const
{
    return steering_speed_pid_;
}

std::optional<WheelMotion> SwerveModule::measuredMotion(uint32_t now_ms) const
{
    using namespace chassis_config::geometry;
    if (!isOnline(now_ms) || !std::isfinite(current_angle_rad_) ||
        !(WHEEL_RADIUS_M > 0.0f) || !(DRIVE_GEAR_RATIO > 0.0f) ||
        (config_.drive_direction != 1 && config_.drive_direction != -1))
        return std::nullopt;

    const float wheel_rpm = config_.drive_direction * drive_.feedback().speed_rpm / DRIVE_GEAR_RATIO;
    const float speed_mps = wheel_rpm * (2.0f * std::numbers::pi_v<float> * WHEEL_RADIUS_M / 60.0f);
    return WheelMotion{config_.position, speed_mps, current_angle_rad_};
}
