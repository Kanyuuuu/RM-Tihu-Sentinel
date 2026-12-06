#pragma once

#include "User/Config/chassis_config.hpp"
#include "User/Control/pid.hpp"
#include "User/Debug/tuning_input.hpp"
#include "User/Device/DM4310.hpp"

namespace dm4310_debug_config
{
inline constexpr auto BUS = chassis_config::modules::CanBus::Can1;
inline constexpr auto DEFAULT_INPUT_SOURCE = tuning_input::Source::Remote;

// 与达妙调试助手中的 CAN ID、Master ID、控制模式和映射量程一致。
inline constexpr DM4310::Config MOTOR{
    .motor_id = 0x01,
    .master_id = 0x11,
    .mode = DM4310::Mode::Mit,
    .p_max_rad = 12.5664f,
    .v_max_rad_s = 30.0f,
    .t_max_nm = 10.0f,
};

// 目标和反馈均为输出轴 RPM，控制器输出为 N·m。
inline constexpr float MAX_RPM = 300.0f;
inline constexpr PidDefaults SPEED_PI{.kp = 0.02f, .ki = 0.08f, .kd = 0.0f, .output_limit = 0.5f};
inline constexpr uint32_t PERIOD_MS = 10;
inline constexpr uint32_t FEEDBACK_TIMEOUT_MS = 50;
inline constexpr uint32_t REMOTE_TIMEOUT_MS = 100;

static_assert(MOTOR.mode == DM4310::Mode::Mit);
static_assert(MAX_RPM > 0 && SPEED_PI.output_limit > 0 && SPEED_PI.output_limit <= MOTOR.t_max_nm);
static_assert(PERIOD_MS > 0 && FEEDBACK_TIMEOUT_MS >= PERIOD_MS);
}
