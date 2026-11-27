#pragma once

#include <cstdint>
#include "User/Algorithm/swerve_kinematics.hpp"
#define CHASSIS_MODE_NORMAL          0
#define CHASSIS_MODE_STEERING_SPEED  1
#define CHASSIS_MODE_DRIVE_SPEED     2

// 可以在这里修改，也可以通过编译器 -D 参数覆盖。
#ifndef CHASSIS_CONTROL_MODE
#define CHASSIS_CONTROL_MODE CHASSIS_MODE_DRIVE_SPEED
#endif

#if CHASSIS_CONTROL_MODE != CHASSIS_MODE_NORMAL && \
    CHASSIS_CONTROL_MODE != CHASSIS_MODE_STEERING_SPEED && \
    CHASSIS_CONTROL_MODE != CHASSIS_MODE_DRIVE_SPEED
#error "Unsupported CHASSIS_CONTROL_MODE"
#endif
#define CHASSIS_SPEED_TUNING (CHASSIS_CONTROL_MODE != CHASSIS_MODE_NORMAL)

// 编译时选择给速来源：0 遥控器，1 VOFA。
#ifndef CHASSIS_DEBUG_RPM_FROM_VOFA
#define CHASSIS_DEBUG_RPM_FROM_VOFA 0
#endif
#if CHASSIS_DEBUG_RPM_FROM_VOFA != 0 && CHASSIS_DEBUG_RPM_FROM_VOFA != 1
#error "Unsupported debug speed source"
#endif

// 一个安装位置对应一条配置，不保存运行状态。
struct SwerveModuleConfig
{
    // 模块相对底盘中心的位置，车体系，单位 m。
    WheelPosition position;

    uint8_t steering_id;
    uint8_t drive_id;

    // 轮组朝向车头时的舵向编码器读数。
    uint16_t steering_zero_raw;

    // 编码器增大对应轮组逆时针：+1；反之：-1。
    int8_t steering_direction;

    // 电机正转对应轮组定义的正向行驶：+1；反之：-1。
    int8_t drive_direction;
};

namespace chassis_config
{
enum class CanBus { Can1, Can2 };
inline constexpr CanBus DRIVE_BUS = CanBus::Can1;
inline constexpr CanBus STEERING_BUS = CanBus::Can1;

// 0 左前、1 右前、2 右后、3 左后。
inline constexpr uint32_t SPEED_DEBUG_MODULE = 0;
// 调参时使用电机反馈坐标下的转子 RPM；整车运行不使用这个限幅。
inline constexpr float DEBUG_MAX_ROTOR_RPM = 2500.0f;

// 沿用当前工程的尺寸占位值，实车装配后确认。
inline constexpr float WHEELBASE_M = 0.40f;
inline constexpr float TRACK_WIDTH_M = 0.30f;

// 尚未确定，0 表示未配置。
// 后续接入速度换算前必须检查 > 0。
inline constexpr float WHEEL_RADIUS_M = 0.0f;

// 沿用当前 M3508 驱动中的原装减速箱参数。
inline constexpr float DRIVE_GEAR_RATIO = 3591.0f / 187.0f;

inline constexpr float HALF_LENGTH_M = WHEELBASE_M * 0.5f;
inline constexpr float HALF_WIDTH_M = TRACK_WIDTH_M * 0.5f;

// 索引固定为左前、右前、右后、左后。
// ID 是通信地址，不由索引推算。
// 零位、方向目前都是占位值，后续按实物标定。
inline constexpr SwerveModuleConfig MODULES[4] = {
    // 0：左前
    {
        .position = {+HALF_LENGTH_M, +HALF_WIDTH_M},
        .steering_id = 1,
        .drive_id = 1,
        .steering_zero_raw = 0,
        .steering_direction = +1,
        .drive_direction = +1
    },

    // 1：右前
    {
        .position = {+HALF_LENGTH_M, -HALF_WIDTH_M},
        .steering_id = 2,
        .drive_id = 2,
        .steering_zero_raw = 0,
        .steering_direction = +1,
        .drive_direction = +1
    },

    // 2：右后
    {
        .position = {-HALF_LENGTH_M, -HALF_WIDTH_M},
        .steering_id = 3,
        .drive_id = 3,
        .steering_zero_raw = 0,
        .steering_direction = +1,
        .drive_direction = +1
    },

    // 3：左后
    {
        .position = {-HALF_LENGTH_M, +HALF_WIDTH_M},
        .steering_id = 4,
        .drive_id = 4,
        .steering_zero_raw = 0,
        .steering_direction = +1,
        .drive_direction = +1
    }
};

// 初始工程值，后续根据实测调整。
inline constexpr float WHEEL_STOP_SPEED_MPS = 0.01f;
inline constexpr uint32_t MOTOR_FEEDBACK_TIMEOUT_MS = 20;
}
