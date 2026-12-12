#include "User/Module/command_arbiter.hpp"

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
