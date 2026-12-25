#pragma once
#include "User/App/board.hpp"
#include "User/Algorithm/chassis_odometry.hpp"
#include <iterator>
#include <numbers>

inline void publishChassisOdometry(const OdometryState& odom)
{
    constexpr float RAD_TO_DEG = 180.0f / std::numbers::pi_v<float>;
    const float channels[] = {
        odom.pose.x_m,                     // CH0 里程计世界系 X，m
        odom.pose.y_m,                     // CH1 里程计世界系 Y，m
        odom.pose.yaw_rad * RAD_TO_DEG,    // CH2 里程计世界系航向，deg（-180 ~ +180）
        odom.total_distance_m,             // CH3 累计行驶路程，m（手推标定轮径）
        odom.velocity.vx,                  // CH4 车体实测前向速度，m/s
        odom.velocity.vy,                  // CH5 车体实测左向速度，m/s
        odom.velocity.wz,                  // CH6 融合后车体角速度，rad/s
        odom.wheel_wz_rad_s,               // CH7 四轮正解角速度，rad/s
        odom.imu_gyro_z_rad_s,             // CH8 IMU 实测角速度，rad/s
        odom.wz_residual_rad_s,            // CH9 角速度残差 |wheel_wz - imu_gyro_z|，rad/s
        odom.kinematic_residual_mps,       // CH10 四轮运动学一致性 RMS 残差，m/s
        odom.slip_detected ? 1.0f : 0.0f   // CH11 打滑/异常标志（0/1）
    };
    static_assert(std::size(channels) == Vofa::CHANNEL_COUNT);
    board::vofa().setChannels(0, channels);
}
