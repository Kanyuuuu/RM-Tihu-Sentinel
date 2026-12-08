#include "chassis_remote.hpp"

#include "User/Config/chassis_config.hpp"
#include <cmath>

namespace
{
float applyDeadzone(float value, float deadzone)
{
    const float mag = std::fabs(value);
    if (mag <= deadzone)
    {
        return 0.0f;
    }
    const float scaled = (mag - deadzone) / (1.0f - deadzone);
    return value > 0.0f ? scaled : -scaled;
}
}

ChassisCommand chassis_remote::makeCommand(const DR16Receiver::NormalizedRC& rc, uint32_t rx_ms)
{
    ChassisCommand cmd{};
    cmd.received_at_ms = rx_ms;
    if (rc.s2 != DR16Receiver::SW_MID)
        return cmd;

    cmd.enabled = true;
    cmd.mode = ChassisMode::Independent;

    if (rc.s1 == DR16Receiver::SW_UP)
    {
        using namespace chassis_config::spin;
        cmd.mode = ChassisMode::Spin;
        cmd.velocity = {
             chassis_config::remote::MAX_LINEAR_MPS * rc.left_y,
            -chassis_config::remote::MAX_LINEAR_MPS * rc.left_x,
             0.0f
        };
        const float trim = std::fabs(rc.right_x) <= STICK_DEADZONE ? 0.0f : -rc.right_x;
        cmd.spin_speed_rad_s = BASE_SPEED_RAD_S + SPEED_TRIM_RAD_S * trim;
        if (std::hypot(rc.left_x, rc.left_y) <= STICK_DEADZONE)
        {
            cmd.velocity.vx = 0.0f;
            cmd.velocity.vy = 0.0f;
        }
        return cmd;
    }

    const float vx_input = applyDeadzone(rc.left_y, chassis_config::remote::STICK_DEADZONE);
    const float vy_input = applyDeadzone(-rc.left_x, chassis_config::remote::STICK_DEADZONE);
    const float wz_input = applyDeadzone(-rc.right_x, chassis_config::remote::STICK_DEADZONE);
    cmd.velocity = {
        chassis_config::remote::MAX_LINEAR_MPS * vx_input,
        chassis_config::remote::MAX_LINEAR_MPS * vy_input,
        chassis_config::remote::MAX_YAW_RAD_S * wz_input
    };
    return cmd;
}
