#pragma once

#include <cstdint>

#include "User/Control/pid.hpp"
#include "User/Device/DM4310.hpp"
#include "User/Device/DrEmpower.hpp"
#include "User/Device/GM6020.hpp"

// 云台三轴唯一配置真源（现场修改 ID、总线、零位、限位角、折叠曲柄角均在此处一处完成）。
namespace gimbal_config
{
enum class CanBus : uint8_t { Can1, Can2 };

// Pitch 轴：大然机器人 PD-01-45D（DrEmpower 通用 CAN 协议，1 Mbps）。
namespace pitch
{
inline constexpr CanBus BUS = CanBus::Can1;
// 出厂默认 ID 通常为 7（取值 1~63；同总线须避开 15/16，且避开 DM4310 所在 32-ID 块）。
inline constexpr uint8_t CAN_ID = 7U;
// 逻辑正方向：抬头（仰角增大）为 +1，反向改为 -1。
inline constexpr int8_t DIRECTION = +1;
// 软件零位：云台水平时电机反馈的 angle_deg（°），不改写电机内部 Flash 零点。
inline constexpr float ZERO_DEG = 0.0f;
// 软件限位角（相对 ZERO_DEG 的逻辑角，°），现场实测行程后填写。
inline constexpr float MIN_DEG = -15.0f;
inline constexpr float MAX_DEG = +20.0f;
// 初测力位混合（0x0B）安全上限：低速小力矩，防止撞坏云台结构。
inline constexpr float MAX_SPEED_RPM = 20.0f;
inline constexpr float MAX_TORQUE_NM = 3.0f;
inline constexpr uint32_t STATE_FEEDBACK_RATE_MS = 2U;
// 遥控右摇杆上下满推时的目标角积分速率（°/s）。
inline constexpr float STICK_MAX_RATE_DEG_S = 60.0f;

static_assert(DIRECTION == 1 || DIRECTION == -1);
static_assert(MIN_DEG < MAX_DEG);
static_assert(MAX_SPEED_RPM > 0.0f && MAX_TORQUE_NM > 0.0f);
static_assert(STATE_FEEDBACK_RATE_MS >= 1U);
}  // namespace pitch

// Yaw 轴：大疆 GM6020（电流模式 0x1FE / 0x2FE，1 Mbps）。
namespace yaw
{
inline constexpr CanBus BUS = CanBus::Can1;
// 现场确认拨码 ID（1~7）与正前方零位编码器值（0~8191）。
inline constexpr uint8_t MOTOR_ID = 1U;
inline constexpr int8_t DIRECTION = +1;
inline constexpr uint16_t ZERO_RAW = 0U;
// 若无 360° 无限位导电滑环，请设为 true 并填入实测安全角度范围防绕线扯断。
inline constexpr bool ENABLE_ANGLE_LIMIT = false;
inline constexpr float MIN_DEG = -90.0f;
inline constexpr float MAX_DEG = +90.0f;
// 串级外环（rad → rad/s）与内环（RPM → 电流 raw）保守初值，现场按实车微调。
inline constexpr PidDefaults ANGLE_PID{25.0f, 0.0f, 0.10f, 15.0f};
inline constexpr PidDefaults SPEED_PID{40.0f, 10.0f, 0.0f, 12000.0f};
inline constexpr float STICK_MAX_RATE_DEG_S = 90.0f;

static_assert(DIRECTION == 1 || DIRECTION == -1);
static_assert(ZERO_RAW < 8192U);
static_assert(MIN_DEG < MAX_DEG);
static_assert(!ENABLE_ANGLE_LIMIT || (MIN_DEG >= -175.0f && MAX_DEG <= 175.0f),
              "Yaw soft angle limits must stay within [-175, +175] deg to avoid +-180 wrap");
}  // namespace yaw

// Roll 折叠轴：达妙 DM4310（驱动四连杆曲柄实现云台折叠与立正自锁保持）。
namespace roll
{
inline constexpr CanBus BUS = CanBus::Can1;
// 默认推荐 PositionVelocity（天然限速 + 内部积分抗重力静差）；
// 现场若电机仍为出厂 MIT 或已切 PositionForce，仅修改此处 mode 即可无缝兼容。
inline constexpr DM4310::Config MOTOR = DM4310::makeConfig(
    0x01U, 0x11U, DM4310::Mode::PositionVelocity, DM4310::Preset::DM4310);
// 曲柄正方向：从折叠展开到立正方向与电机编码器正向一致填 +1，反之填 -1。
inline constexpr int8_t DIRECTION = +1;
// 折叠收拢与展开立正对应的【DM4310 曲柄电机轴角度】（°），现场手掰读 VOFA CH7 填入。
// 注意：四连杆机构中云台立正 90° 对应的曲柄电机转角未必等于 90°，以后改连杆只改这两行。
inline constexpr float FOLDED_MOTOR_DEG = 0.0f;
inline constexpr float UPRIGHT_MOTOR_DEG = 90.0f;
// 软件斜坡翻转速率（°/s），默认 45°/s 柔和展开/收回，避免猛甩。
inline constexpr float RAMP_DEG_S = 45.0f;
// 各达妙驱动模式对应运行参数：
inline constexpr float POS_VEL_SPEED_LIMIT_RAD_S = 1.5f;   // PositionVelocity 硬件速度上限
inline constexpr float POS_FORCE_CURRENT_FRACTION = 0.40f; // PositionForce 最大电流比例 [0, 1]
inline constexpr float MIT_KP = 20.0f;                     // MIT 模式位置刚度
inline constexpr float MIT_KD = 1.2f;                      // MIT 模式阻尼

static_assert(MOTOR.mode != DM4310::Mode::Velocity,
              "Roll folding axis requires PositionVelocity, PositionForce, or Mit mode");
static_assert(DIRECTION == 1 || DIRECTION == -1);
static_assert(RAMP_DEG_S > 0.0f);
static_assert(POS_VEL_SPEED_LIMIT_RAD_S > 0.0f);
static_assert(POS_FORCE_CURRENT_FRACTION > 0.0f && POS_FORCE_CURRENT_FRACTION <= 1.0f);
}  // namespace roll

namespace remote
{
inline constexpr float STICK_DEADZONE = 0.06f;
}  // namespace remote

namespace safety
{
inline constexpr uint8_t MOTOR_OVER_TEMP_C = 85U;
inline constexpr uint8_t MOTOR_TEMP_RECOVER_C = 75U;
inline constexpr uint32_t CAN_TX_FAILURE_LIMIT = 5U;
inline constexpr uint32_t CAN_TX_RECOVERY_CYCLES = 25U;
static_assert(MOTOR_TEMP_RECOVER_C < MOTOR_OVER_TEMP_C);
static_assert(CAN_TX_FAILURE_LIMIT > 0U && CAN_TX_RECOVERY_CYCLES > 0U);
}  // namespace safety

namespace timing
{
inline constexpr uint32_t CONTROL_PERIOD_MS = 2U;
inline constexpr uint32_t CONTROL_INTERVAL_TIMEOUT_MS = 20U;
inline constexpr uint32_t COMMAND_TIMEOUT_MS = 100U;
inline constexpr uint32_t FEEDBACK_TIMEOUT_MS = 30U;
inline constexpr uint32_t PITCH_SETUP_RETRY_MS = 200U;
inline constexpr uint32_t ROLL_MODE_SYNC_RETRY_MS = 200U;
}  // namespace timing

// ============================================================================
// 编译期 CAN ID 冲突校验：同总线时拦截大然 32-ID 块、GM6020、DM4310 任何重叠。
// ============================================================================
namespace detail
{
constexpr bool inDrEmpowerBlock(uint32_t std_id)
{
    constexpr DrEmpower pitch_dev{pitch::CAN_ID};
    return std_id >= pitch_dev.stdIdBase() && std_id <= pitch_dev.stdIdEnd();
}

constexpr uint32_t dmCommandId()
{
    return static_cast<uint32_t>(roll::MOTOR.motor_id) + static_cast<uint32_t>(roll::MOTOR.mode);
}

constexpr bool validGimbalCanAllocation()
{
    constexpr DrEmpower pitch_dev{pitch::CAN_ID};
    constexpr GM6020 yaw_dev{yaw::MOTOR_ID};
    constexpr uint32_t dm_cmd = dmCommandId();
    constexpr uint32_t dm_fb = roll::MOTOR.master_id;

    if (!pitch_dev.hasValidId() || !yaw_dev.hasValidId())
    {
        return false;
    }
    if (dm_cmd >= 0x7FFU || dm_fb > 0x7FFU || dm_cmd == dm_fb)
    {
        return false;
    }

    if (pitch::BUS == yaw::BUS)
    {
        if (inDrEmpowerBlock(yaw_dev.commandId()) || inDrEmpowerBlock(yaw_dev.feedbackId()))
        {
            return false;
        }
    }
    if (pitch::BUS == roll::BUS)
    {
        if (inDrEmpowerBlock(dm_cmd) || inDrEmpowerBlock(dm_fb) ||
            inDrEmpowerBlock(DM4310::SERVICE_ID))
        {
            return false;
        }
    }
    if (yaw::BUS == roll::BUS)
    {
        if (yaw_dev.commandId() == dm_cmd || yaw_dev.commandId() == dm_fb ||
            yaw_dev.feedbackId() == dm_cmd || yaw_dev.feedbackId() == dm_fb)
        {
            return false;
        }
    }
    return true;
}

static_assert(validGimbalCanAllocation(),
              "Gimbal CAN ID collision detected on shared bus (check pitch/yaw/roll IDs)");
}  // namespace detail
}  // namespace gimbal_config
