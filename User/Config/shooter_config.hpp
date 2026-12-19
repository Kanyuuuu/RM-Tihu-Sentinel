#pragma once

#include <cstdint>

#include "User/Control/pid.hpp"
#include "User/Device/M2006.hpp"
#include "User/Device/M3508.hpp"

// 发射机构唯一配置真源（总线、三电机 ID/方向、摩擦轮档位转速、拨弹限速、PID 与堵转保护均在此处集中管理）。
namespace shooter_config
{
enum class CanBus : uint8_t { Can1, Can2 };

namespace motors
{
// 发射机构三电机（左/右无减速箱 M3508 摩擦轮 + M2006 拨弹盘）共用同一 CAN 总线与单帧控制。
inline constexpr CanBus BUS = CanBus::Can1;
inline constexpr uint8_t FRIC_LEFT_ID = 1U;
inline constexpr uint8_t FRIC_RIGHT_ID = 2U;
inline constexpr uint8_t FEEDER_ID = 3U;

// 逻辑正方向：两只摩擦轮应对转将弹丸向外推出；实测若装反，直接互换正负号即可。
inline constexpr int8_t FRIC_LEFT_DIR = +1;
inline constexpr int8_t FRIC_RIGHT_DIR = -1;
inline constexpr int8_t FEEDER_DIR = +1;

static_assert(FRIC_LEFT_DIR == 1 || FRIC_LEFT_DIR == -1);
static_assert(FRIC_RIGHT_DIR == 1 || FRIC_RIGHT_DIR == -1);
static_assert(FEEDER_DIR == 1 || FEEDER_DIR == -1);
static_assert(M3508{FRIC_LEFT_ID}.hasValidId() &&
              M3508{FRIC_RIGHT_ID}.hasValidId() &&
              M2006{FEEDER_ID}.hasValidId(),
              "Shooter motor IDs must be in valid DJI range [1..8]");
static_assert(FRIC_LEFT_ID != FRIC_RIGHT_ID &&
              FRIC_LEFT_ID != FEEDER_ID &&
              FRIC_RIGHT_ID != FEEDER_ID,
              "Shooter motor IDs must be unique on the shooter CAN bus");
static_assert(M3508{FRIC_LEFT_ID}.commandId() == M3508{FRIC_RIGHT_ID}.commandId() &&
              M3508{FRIC_LEFT_ID}.commandId() == M2006{FEEDER_ID}.commandId(),
              "All 3 shooter motors must share the same CAN command frame (0x200 or 0x1FF)");
}  // namespace motors

namespace friction
{
// 无减速箱 M3508，单位即为输出轴 RPM；s1 中档低速验向与动平衡，s1 上档高速闭环。
inline constexpr float LOW_RPM = 2500.0f;
inline constexpr float HIGH_RPM = 5500.0f;
inline constexpr float RAMP_RPM_PER_S = 4000.0f;
inline constexpr float READY_RATIO = 0.80f;
inline constexpr float STOPPED_RPM = 100.0f;
// 裸 3508 惯量小，采用柔和 PI。
inline constexpr PidDefaults SPEED_PID{12.0f, 0.8f, 0.0f, 12000.0f};

static_assert(LOW_RPM > 0.0f && HIGH_RPM >= LOW_RPM);
static_assert(RAMP_RPM_PER_S > 0.0f);
static_assert(READY_RATIO > 0.0f && READY_RATIO <= 1.0f);
}  // namespace friction

namespace feeder
{
// M2006 原装减速比 36:1；9000 RPM ≈ 输出轴 250 RPM。
inline constexpr float MAX_ROTOR_RPM = 9000.0f;
inline constexpr float REVERSE_MAX_ROTOR_RPM = 3600.0f;
inline constexpr float WHEEL_DEADZONE = 0.06f;
// M2006 限流 6000/10000 保护机械防烧。
inline constexpr PidDefaults SPEED_PID{10.0f, 0.5f, 0.0f, 6000.0f};

static_assert(MAX_ROTOR_RPM > 0.0f && REVERSE_MAX_ROTOR_RPM > 0.0f);
static_assert(WHEEL_DEADZONE >= 0.0f && WHEEL_DEADZONE < 0.5f);
}  // namespace feeder

namespace jam
{
// M2006 无温度传感器，依靠大电流 + 低转速超时触发堵转保护（正转堵转先短时反转退弹再锁停）。
inline constexpr int16_t CURRENT_RAW = 5000;
inline constexpr int16_t LOW_SPEED_RPM = 150;
inline constexpr float ACTIVE_CMD_RPM = 300.0f;
inline constexpr uint32_t CONFIRM_MS = 300U;
inline constexpr float UNJAM_REVERSE_RPM = -1500.0f;
inline constexpr uint32_t UNJAM_DURATION_MS = 200U;

static_assert(CURRENT_RAW > 0 && LOW_SPEED_RPM > 0);
static_assert(CONFIRM_MS > 0U && UNJAM_DURATION_MS > 0U);
}  // namespace jam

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

static_assert(CONTROL_PERIOD_MS > 0U);
static_assert(FEEDBACK_TIMEOUT_MS > CONTROL_PERIOD_MS);
}  // namespace timing
}  // namespace shooter_config
