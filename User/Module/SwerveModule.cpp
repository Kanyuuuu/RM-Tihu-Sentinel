#include "SwerveModule.hpp"

#include <cmath>
#include <algorithm>

SwerveModule::SwerveModule(const SwerveModuleConfig& module_config)
    : config_(module_config),
      steering_(module_config.steering_id),
      drive_(module_config.drive_id)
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

bool SwerveModule::onSteeringFrame(
    const CanFrame& frame,
    uint32_t now_ms)
{
    if (!steering_.onFrame(frame))
    {
        return false;
    }

    steering_received_ = true;
    steering_last_rx_ = now_ms;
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

    drive_received_ = true;
    drive_last_rx_ = now_ms;
    return true;
}

bool SwerveModule::isSteeringOnline(uint32_t now_ms) const
{
    return steering_received_ &&
           (now_ms - steering_last_rx_ <
            chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS);
}

bool SwerveModule::isDriveOnline(uint32_t now_ms) const
{
    return drive_received_ &&
           (now_ms - drive_last_rx_ <
            chassis_config::MOTOR_FEEDBACK_TIMEOUT_MS);
}

bool SwerveModule::isOnline(uint32_t now_ms) const
{
    return isSteeringOnline(now_ms) && isDriveOnline(now_ms);
}

void SwerveModule::setCurrents(WheelCurrent currents)
{
    drive_.setCurrentRaw(currents.drive);
    steering_.setCurrentRaw(currents.steer);
}

void SwerveModule::resetControl()
{
    drive_speed_pid_.reset();
    steering_angle_pid_.reset();
    steering_speed_pid_.reset();

    target_.reset();
    setCurrents({});
    steering_.setVoltageRaw(0);
}

std::optional<SwerveWheelTarget> SwerveModule::prepareTarget(
    SwerveWheelTarget raw_target, uint32_t now_ms)
{
    // 这里只检查参数范围，不代表已经完成实物标定。
    const bool calibration_valid =
        config_.steering_zero_raw < 8192 &&
        (config_.steering_direction == 1 ||
         config_.steering_direction == -1);

    if (!isSteeringOnline(now_ms) || !calibration_valid)
    {
        target_.reset();
        return std::nullopt;
    }

    constexpr float RAD_PER_COUNT =
        2.0f * 3.14159265358979323846f / 8192.0f;

    // 先转成有符号整数，再计算编码器与零位的差。
    const int32_t delta =
        static_cast<int32_t>(steering_.feedback().angle_raw) -
        static_cast<int32_t>(config_.steering_zero_raw);

    current_angle_rad_ = wrapAngleRad(
        static_cast<float>(config_.steering_direction) *
        static_cast<float>(delta) * RAD_PER_COUNT
    );

    // 首次使能或反馈恢复后，从实际舵角开始保持。
    const float hold_angle_rad = target_ ? target_->angle_rad : current_angle_rad_;
    target_ = optimizeSwerveTarget(
        raw_target,
        current_angle_rad_,
        hold_angle_rad,
        chassis_config::WHEEL_STOP_SPEED_MPS
    );
    return target_;
}

int16_t SwerveModule::updateDriveControl(
    const std::optional<SwerveWheelTarget>& target, float dt_s, uint32_t now_ms)
{
    // 编译期计算换算系数；轮径未配置时不进行除法。
    constexpr float MPS_TO_MOTOR_RPM =
        (chassis_config::WHEEL_RADIUS_M > 0.0f &&
         chassis_config::DRIVE_GEAR_RATIO > 0.0f)
        ? (60.0f * chassis_config::DRIVE_GEAR_RATIO /
           (2.0f * 3.14159265358979323846f *
            chassis_config::WHEEL_RADIUS_M))
        : 0.0f;

    if (!target || !isSteeringOnline(now_ms) || MPS_TO_MOTOR_RPM <= 0.0f ||
        (config_.drive_direction != 1 && config_.drive_direction != -1))
    {
        drive_speed_pid_.reset();
        return 0;
    }

    const float target_rpm = target->speed_mps * MPS_TO_MOTOR_RPM *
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

    // 沿用原有角度环算法，输出单位为 rad/s。
    return steering_angle_pid_.update(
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
    return steering_speed_pid_.update(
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
    if (!isSteeringOnline(now_ms) ||
        !std::isfinite(target_rpm) ||
        !std::isfinite(dt_s) ||
        dt_s <= 0.0f)
    {
        steering_angle_pid_.reset();
        steering_speed_pid_.reset();
        return 0;
    }

    const float current_raw = steeringSpeedLoop(
        target_rpm,
        static_cast<float>(steering_.feedback().speed_rpm),
        dt_s
    );

    // 最终输出限制在电机类支持的电流指令范围内。
    // PID 自身的输出限幅仍然保留。
    return static_cast<int16_t>(
        std::clamp(current_raw, -16384.0f, 16384.0f)
    );
}

int16_t SwerveModule::updateSteeringControl(
    const std::optional<SwerveWheelTarget>& target, float dt_s, uint32_t now_ms)
{
    // 先检查角度控制所需的反馈和目标。
    if (!target || !isSteeringOnline(now_ms) ||
        !std::isfinite(target->angle_rad) ||
        !std::isfinite(current_angle_rad_))
    {
        steering_angle_pid_.reset();
        steering_speed_pid_.reset();
        return 0;
    }

    // 角度外环：得到舵轮坐标下的目标角速度。
    const float target_omega_rad_s = steeringAngleLoop(
        target->angle_rad,
        current_angle_rad_,
        dt_s
    );

    constexpr float RAD_S_TO_RPM =
        60.0f / (2.0f * 3.14159265358979323846f);

    // 换算成电机坐标下的 RPM。
    const float target_rpm =
        target_omega_rad_s *
        RAD_S_TO_RPM *
        static_cast<float>(config_.steering_direction);

    // 通过公共速度控制入口执行内环。
    return updateSteeringSpeedControl(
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

    if (config_.steering_id < 1 || config_.steering_id > 7 ||
        config_.drive_id < 1 || config_.drive_id > 8)
    {
        return false;
    }

    // 与当前两种电机的反馈 ID 规则一致。
    CanRxSlot* steering_rx =
        steering_bus.mailbox(0x204u + config_.steering_id);

    CanRxSlot* drive_rx =
        drive_bus.mailbox(0x200u + config_.drive_id);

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

static bool setSpeedGains(
    PID& pid,
    float kp,
    float ki,
    float kd)
{
    // 速度环只接受有限的非负增益。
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

bool SwerveModule::setSteeringSpeedGains(float kp, float ki, float kd)
{
    return setSpeedGains(steering_speed_pid_, kp, ki, kd);
}

bool SwerveModule::setDriveSpeedGains(float kp, float ki, float kd)
{
    return setSpeedGains(drive_speed_pid_, kp, ki, kd);
}

const PID& SwerveModule::driveSpeedPid() const
{
    return drive_speed_pid_;
}

const PID& SwerveModule::steeringSpeedPid() const
{
    return steering_speed_pid_;
}
