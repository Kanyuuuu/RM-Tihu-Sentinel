#include "chassis_remote.hpp"

#include "User/Config/chassis_config.hpp"

#include <algorithm>
#include <cmath>

namespace
{
struct StickVec2
{
    float x = 0.0f;
    float y = 0.0f;
};

float applyDeadzone(float value, float deadzone)
{
    const float mag = std::fabs(value);
    if (!std::isfinite(mag) || mag <= deadzone)
    {
        return 0.0f;
    }
    const float clamped = std::min(mag, 1.0f);
    const float scaled = (clamped - deadzone) / (1.0f - deadzone);
    return value > 0.0f ? scaled : -scaled;
}

// 二维圆形死区 + 单位圆限幅 + 线性重映射：保持方向无畸变，避免对角满推出现 √2 超速。
StickVec2 applyCircularDeadzone(float x, float y, float deadzone)
{
    const float mag = std::hypot(x, y);
    if (!std::isfinite(mag) || mag <= deadzone)
    {
        return {};
    }
    const float clamped = std::min(mag, 1.0f);
    const float scaled = (clamped - deadzone) / (1.0f - deadzone);
    const float gain = scaled / mag;
    return {x * gain, y * gain};
}
}  // namespace

ChassisCommand chassis_remote::makeCommand(const DR16Receiver::NormalizedRC& rc, uint32_t rx_ms)
{
    ChassisCommand cmd{};
    cmd.received_at_ms = rx_ms;
    if (rc.s2 != DR16Receiver::SW_MID)
    {
        return cmd;
    }

    cmd.enabled = true;
    cmd.mode = ChassisMode::Independent;

    if (rc.s1 == DR16Receiver::SW_UP)
    {
        using namespace chassis_config::spin;
        cmd.mode = ChassisMode::Spin;
        const StickVec2 linear = applyCircularDeadzone(rc.left_y, -rc.left_x, STICK_DEADZONE);
        cmd.velocity = {
            chassis_config::remote::MAX_LINEAR_MPS * linear.x,
            chassis_config::remote::MAX_LINEAR_MPS * linear.y,
            0.0f
        };
        const float trim = applyDeadzone(-rc.right_x, STICK_DEADZONE);
        cmd.spin_speed_rad_s = BASE_SPEED_RAD_S + SPEED_TRIM_RAD_S * trim;
        return cmd;
    }

    const StickVec2 linear = applyCircularDeadzone(
        rc.left_y, -rc.left_x, chassis_config::remote::STICK_DEADZONE);
    const float wz_input = applyDeadzone(-rc.right_x, chassis_config::remote::STICK_DEADZONE);
    cmd.velocity = {
        chassis_config::remote::MAX_LINEAR_MPS * linear.x,
        chassis_config::remote::MAX_LINEAR_MPS * linear.y,
        chassis_config::remote::MAX_YAW_RAD_S * wz_input
    };
    return cmd;
}
