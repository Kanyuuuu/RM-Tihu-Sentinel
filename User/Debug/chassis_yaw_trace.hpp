#pragma once
#include "User/App/board.hpp"
#include "User/Module/chassis.hpp"
#include <iterator>
#include <limits>
#include <numbers>

inline void publishChassisYaw(const ChassisStatus& status,
                              const HeadingSample& imu,
                              const std::optional<ChassisVelocity>& wheel,
                              const PID& yaw_pid,
                              uint8_t hold_mode,
                              float cmd_wz_rad_s,
                              uint32_t now_ms)
{
    constexpr float RAD_TO_DEG = 180.0f / std::numbers::pi_v<float>;
    const float missing = std::numeric_limits<float>::quiet_NaN();
    const bool imu_ok = imu.fresh(now_ms, chassis_config::spin::HEADING_TIMEOUT_MS);
    const float imu_yaw_deg = imu_ok ? (imu.yaw_rad * RAD_TO_DEG) : missing;
    const float target_yaw_deg = status.heading_locked
        ? (status.locked_yaw_rad * RAD_TO_DEG)
        : imu_yaw_deg;
    const float yaw_err_deg = status.heading_locked
        ? (status.heading_yaw_error_rad * RAD_TO_DEG)
        : 0.0f;
    const float wheel_wz = wheel ? wheel->wz : missing;

    const float channels[] = {
        target_yaw_deg,                          // CH0 目标锁存航向角，deg（未锁时跟随 CH1）
        imu_yaw_deg,                             // CH1 IMU 实测航向角，deg（-180 ~ +180）
        yaw_err_deg,                             // CH2 航向角误差（target - imu），deg
        status.control_velocity.wz,              // CH3 底盘角速度给定（经斜坡），rad/s
        imu_ok ? imu.gyro_z_rad_s : missing,     // CH4 IMU 实测角速度，rad/s
        wheel_wz,                                // CH5 四轮正解角速度，rad/s
        static_cast<float>(hold_mode),           // CH6 VOFA yaw.hold 模式（0 关 / 1 直行 / 2 原地+直行）
        status.heading_locked ? 1.0f : 0.0f,     // CH7 航向锁生效状态（0 / 1）
        yaw_pid.kp,                              // CH8 当前生效 yaw.kp
        yaw_pid.ki,                              // CH9 当前生效 yaw.ki
        yaw_pid.kd,                              // CH10 当前生效 yaw.kd
        cmd_wz_rad_s                             // CH11 原始旋转指令 cmd.velocity.wz，rad/s
    };
    static_assert(std::size(channels) == Vofa::CHANNEL_COUNT);
    board::vofa().setChannels(0, channels);
}
