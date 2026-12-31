#include "User/Module/command_arbiter.hpp"

#include <algorithm>
#include <cmath>

ArbiterResult arbitrateChassisCommand(const ArbiterInput& in)
{
    // 1. 最高铁律：遥控在线且拨杆在急停档（s2 上/下）→ 一票否决，强制 NoForce。
    if (in.remote_fresh && in.remote_estop)
    {
        return {
            ChassisCommand{
                .mode = ChassisMode::NoForce,
                .received_at_ms = in.remote_cmd.received_at_ms,
                .enabled = false
            },
            CommandSource::Remote,
            true
        };
    }

    // 2. 遥控在线且未显式移交自动控制 → 遥控手操优先。
    if (in.remote_fresh && !in.remote_handover_auto)
    {
        return {in.remote_cmd, CommandSource::Remote, true};
    }

    // 3. 满足自动许可条件且上位机指令新鲜 → 放行上位机导航。
    const bool auto_permitted =
        (in.remote_fresh && in.remote_handover_auto) ||
        (!in.remote_fresh && in.allow_auto_without_remote);
    if (in.auto_fresh && auto_permitted)
    {
        return {in.auto_cmd, CommandSource::AutoNav, true};
    }

    // 4. 全部断联、未获自动许可或自动命令超时 → 安全回退 NoForce。
    return {ChassisCommand{}, CommandSource::None, false};
}

RemoteAutoHandover::RemoteAutoHandover(const RemoteAutoHandoverConfig& config)
    : config_(config)
{
}

void RemoteAutoHandover::reset()
{
    latched_ = false;
    holding_engage_ = false;
    hold_start_ms_ = 0U;
    require_wheel_neutral_ = true;
}

bool RemoteAutoHandover::update(const RemoteAutoHandoverInput& in)
{
    if (!in.remote_fresh || in.remote_estop || !in.s1_mid)
    {
        reset();
        return false;
    }

    if (!std::isfinite(in.wheel))
    {
        reset();
        return false;
    }

    if (latched_)
    {
        // 锁存期间屏蔽摇杆，防止误碰切回遥控手操；仅反拨滚轮（或前序急停/切 s1/断联）退出。
        if (in.wheel <= config_.wheel_release_threshold)
        {
            reset();
            return false;
        }
        return true;
    }

    if (!std::isfinite(in.left_x) ||
        !std::isfinite(in.left_y) ||
        !std::isfinite(in.right_x))
    {
        reset();
        return false;
    }

    const float max_stick = std::max({
        std::fabs(in.left_x),
        std::fabs(in.left_y),
        std::fabs(in.right_x)
    });

    if (require_wheel_neutral_)
    {
        if (std::fabs(in.wheel) <= config_.wheel_neutral_threshold)
        {
            require_wheel_neutral_ = false;
        }
        holding_engage_ = false;
        return false;
    }

    const bool engage_condition =
        (in.wheel >= config_.wheel_engage_threshold) &&
        (max_stick <= config_.stick_center_threshold);
    if (!engage_condition)
    {
        holding_engage_ = false;
        return false;
    }

    if (!holding_engage_)
    {
        holding_engage_ = true;
        hold_start_ms_ = in.now_ms;
    }

    if ((in.now_ms - hold_start_ms_) >= config_.engage_hold_ms)
    {
        latched_ = true;
        holding_engage_ = false;
        return true;
    }

    return false;
}
