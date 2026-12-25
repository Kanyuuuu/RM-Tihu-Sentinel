#pragma once
#include "User/App/board.hpp"
#include "User/Module/chassis.hpp"
#include <iterator>
#include <limits>
#include <numbers>

inline void publishChassisMotion(const ChassisStatus& status, const HeadingSample& imu,
                                const std::optional<ChassisVelocity>& wheel, uint32_t now_ms)
{
    constexpr float RAD_TO_DEG = 180.0f / std::numbers::pi_v<float>;
    const float missing = std::numeric_limits<float>::quiet_NaN();
    const bool imu_ok = imu.fresh(now_ms, chassis_config::spin::HEADING_TIMEOUT_MS);
    const auto measured = wheel.value_or(ChassisVelocity{missing, missing, missing});
    const float channels[] = {
        status.control_velocity.wz,                       // CH0 底盘角速度给定，rad/s
        imu_ok ? imu.gyro_z_rad_s : missing,              // CH1 IMU 角速度，rad/s
        measured.wz,                                      // CH2 四轮估计角速度，rad/s
        measured.vx,                                      // CH3 车体前向速度，m/s
        measured.vy,                                      // CH4 车体左向速度，m/s
        imu_ok ? (imu.yaw_rad * RAD_TO_DEG) : missing,    // CH5 IMU 航向，deg（-180 ~ +180）
        imu_ok ? 1.0f : 0.0f,                             // CH6 IMU 有效
        wheel.has_value() ? 1.0f : 0.0f,                  // CH7 四轮反馈有效
        status.available_power_w,                         // CH8 当前可用驱动功率上限，W
        status.predicted_raw_power_w,                     // CH9 限幅前预测驱动总功率，W
        status.predicted_power_w,                         // CH10 限幅后预测驱动总功率，W
        status.drive_power_scale,                         // CH11 驱动电流缩放系数 [0, 1]
    };
    static_assert(std::size(channels) == Vofa::CHANNEL_COUNT);
    board::vofa().setChannels(0, channels);
}
