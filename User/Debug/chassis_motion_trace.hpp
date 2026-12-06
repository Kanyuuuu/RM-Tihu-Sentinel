#pragma once
#include "User/Module/Vofa.hpp"
#include "User/Module/chassis.hpp"
#include <iterator>
#include <limits>

inline void publishChassisMotion(const ChassisStatus& status, const HeadingSample& imu,
                                const std::optional<ChassisVelocity>& wheel, uint32_t now_ms)
{
    const float missing = std::numeric_limits<float>::quiet_NaN();
    const bool imu_ok = imu.fresh(now_ms, chassis_config::spin::HEADING_TIMEOUT_MS);
    const auto measured = wheel.value_or(ChassisVelocity{missing, missing, missing});
    const float channels[] = {
        status.control_velocity.wz,           // CH0 底盘角速度给定，rad/s
        imu_ok ? imu.gyro_z_rad_s : missing, // CH1 IMU 角速度，rad/s
        measured.wz,                         // CH2 四轮估计角速度，rad/s
        measured.vx,                         // CH3 车体前向速度，m/s
        measured.vy,                         // CH4 车体左向速度，m/s
        imu_ok ? imu.yaw_rad : missing,      // CH5 IMU 航向，rad
        imu_ok ? 1.0f : 0.0f,                // CH6 IMU 有效
        wheel.has_value() ? 1.0f : 0.0f,     // CH7 四轮反馈有效
    };
    vofa.set_channels(0, channels, std::size(channels));
}
