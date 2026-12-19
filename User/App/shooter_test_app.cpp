#include "User/App/app_entry.h"
#include "User/App/board.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <limits>

#include "cmsis_os.h"
#include "main.h"

#include "User/Config/chassis_config.hpp"
#include "User/Control/pid.hpp"
#include "User/Control/ramp.hpp"
#include "User/Debug/tuning_input.hpp"
#include "User/Device/M2006.hpp"
#include "User/Device/M3508.hpp"
#include "User/Platform/delta_timer.hpp"
#include "User/Platform/time.hpp"

namespace
{
// ============================================================================
// 发射机构机械单独测试配置（按需直接修改此处常量并重编 shooter-test 目标）
// ============================================================================
namespace shooter_test_config
{
// 全部接入 CAN1，共用 0x200 单帧控制。
inline constexpr uint8_t FRIC_LEFT_ID = 1U;   // 摩擦轮 1（无减速箱 M3508）
inline constexpr uint8_t FRIC_RIGHT_ID = 2U;  // 摩擦轮 2（无减速箱 M3508）
inline constexpr uint8_t FEEDER_ID = 3U;      // 拨弹盘（M2006 / C610）

// 逻辑正方向：两只摩擦轮应对转把弹往外射；实测若装反，直接互换正负号即可。
inline constexpr int8_t FRIC_LEFT_DIR = +1;
inline constexpr int8_t FRIC_RIGHT_DIR = -1;
inline constexpr int8_t FEEDER_DIR = +1;

static_assert(FRIC_LEFT_DIR == 1 || FRIC_LEFT_DIR == -1);
static_assert(FRIC_RIGHT_DIR == 1 || FRIC_RIGHT_DIR == -1);
static_assert(FEEDER_DIR == 1 || FEEDER_DIR == -1);

// 摩擦轮目标转速（无减速箱 M3508，单位即为输出轴 RPM）：
// s1 中档：低速验向与动平衡；s1 上档：高速闭环测试。
inline constexpr float FRIC_LOW_RPM = 2500.0f;
inline constexpr float FRIC_HIGH_RPM = 5500.0f;
inline constexpr float FRIC_RAMP_RPM_PER_S = 4000.0f;
inline constexpr float FRIC_READY_RATIO = 0.80f;
inline constexpr float FRIC_STOPPED_RPM = 100.0f;

// 拨弹盘目标转子转速（M2006 原装减速比 36:1；9000 RPM ≈ 输出轴 250 RPM）。
inline constexpr float FEEDER_MAX_ROTOR_RPM = 9000.0f;
inline constexpr float FEEDER_REVERSE_MAX_ROTOR_RPM = 3600.0f;
inline constexpr float WHEEL_DEADZONE = 0.06f;

// 速度环初始 PID（裸 3508 惯量小取柔和 PI；2006 限流 6000/10000 保护机械防烧）。
inline constexpr PidDefaults FRIC_SPEED_PID{12.0f, 0.8f, 0.0f, 12000.0f};
inline constexpr PidDefaults FEEDER_SPEED_PID{10.0f, 0.5f, 0.0f, 6000.0f};

// M2006 无温度传感器，依靠大电流 + 低转速超时触发堵转保护（正转堵转先短时反转退弹再锁停）。
inline constexpr int16_t JAM_CURRENT_RAW = 5000;
inline constexpr int16_t JAM_LOW_SPEED_RPM = 150;
inline constexpr float JAM_ACTIVE_CMD_RPM = 300.0f;
inline constexpr uint32_t JAM_CONFIRM_MS = 300U;
inline constexpr float UNJAM_REVERSE_RPM = -1500.0f;
inline constexpr uint32_t UNJAM_DURATION_MS = 200U;
}  // namespace shooter_test_config

enum class ShooterState : uint8_t
{
    EmergencyStop = 0,  // s2 上/下档、断联、电机离线、过温或总线故障
    Standby = 1,        // s2 中档 + s1 下档：摩擦轮软停待机
    Running = 2,        // s2 中档 + s1 中/上档：摩擦轮闭环，ch4 控拨弹盘
    JamProtect = 3      // M2006 堵转退弹或堵转锁停（ch4 回中解锁）
};

enum class JamState : uint8_t
{
    Normal = 0,
    UnjamReverse = 1,
    Latched = 2
};

template <typename MotorType>
struct MotorChannel
{
    MotorType motor;
    CanMailbox rx{};
    bool received = false;
    bool invalid = false;
    uint32_t last_rx_ms = 0U;

    explicit constexpr MotorChannel(uint8_t id) : motor(id) {}

    bool bind(ICanBus& bus)
    {
        return motor.hasValidId() && bus.subscribe(motor.feedbackId(), rx);
    }

    void updateFeedback()
    {
        CanRxFrame frame{};
        if (!rx.take(frame))
        {
            return;
        }
        invalid = !motor.parseFeedbackFrame(frame.frame);
        if (!invalid)
        {
            received = true;
            last_rx_ms = frame.received_at_ms;
        }
    }

    bool isOnline(uint32_t now_ms) const
    {
        return received && !invalid &&
               (now_ms - last_rx_ms < chassis_config::timing::MOTOR_FEEDBACK_TIMEOUT_MS);
    }
};

class SingleThermalGuard
{
public:
    bool update(bool online, uint8_t temp_c)
    {
        if (online && temp_c >= chassis_config::safety::MOTOR_OVER_TEMP_C)
        {
            latched_ = true;
        }
        else if (online && temp_c <= chassis_config::safety::MOTOR_TEMP_RECOVER_C)
        {
            latched_ = false;
        }
        return online && !latched_;
    }

    bool overTemperature() const { return latched_; }

private:
    bool latched_ = false;
};

class SingleBusTxGuard
{
public:
    bool fault() const { return fault_; }

    bool submit(ICanBus& bus, CanFrame& frame, bool packed)
    {
        using namespace chassis_config::safety;
        const bool probe = CAN_TX_FAILURE_LIMIT > 1U &&
                           consecutive_failures_ >= CAN_TX_FAILURE_LIMIT - 1U;
        const bool force_zero = !packed || fault_ || probe;
        if (force_zero)
        {
            std::memset(frame.data, 0, sizeof(frame.data));
        }

        const auto tx = bus.sendLatestFrame(frame);
        if (tx.submitted && !tx.replaced_pending)
        {
            consecutive_failures_ = 0U;
        }
        else if (consecutive_failures_ < std::numeric_limits<uint32_t>::max())
        {
            ++consecutive_failures_;
        }

        if (!packed || consecutive_failures_ >= CAN_TX_FAILURE_LIMIT)
        {
            fault_ = true;
        }

        if (fault_ && packed && consecutive_failures_ == 0U)
        {
            if (++recovery_cycles_ >= CAN_TX_RECOVERY_CYCLES)
            {
                fault_ = false;
                recovery_cycles_ = 0U;
            }
        }
        else
        {
            recovery_cycles_ = 0U;
        }
        return !force_zero;
    }

private:
    uint32_t consecutive_failures_ = 0U;
    uint32_t recovery_cycles_ = 0U;
    bool fault_ = false;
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

static_assert(
    M3508{shooter_test_config::FRIC_LEFT_ID}.commandId() ==
        M3508{shooter_test_config::FRIC_RIGHT_ID}.commandId() &&
    M3508{shooter_test_config::FRIC_LEFT_ID}.commandId() ==
        M2006{shooter_test_config::FEEDER_ID}.commandId(),
    "All 3 shooter test motors must share the same CAN command frame");
static_assert(
    shooter_test_config::FRIC_LEFT_ID != shooter_test_config::FRIC_RIGHT_ID &&
    shooter_test_config::FRIC_LEFT_ID != shooter_test_config::FEEDER_ID &&
    shooter_test_config::FRIC_RIGHT_ID != shooter_test_config::FEEDER_ID,
    "Shooter test motor IDs must be unique on CAN1");

MotorChannel<M3508> fric_left{shooter_test_config::FRIC_LEFT_ID};
MotorChannel<M3508> fric_right{shooter_test_config::FRIC_RIGHT_ID};
MotorChannel<M2006> feeder{shooter_test_config::FEEDER_ID};

PID fric_left_pid{shooter_test_config::FRIC_SPEED_PID};
PID fric_right_pid{shooter_test_config::FRIC_SPEED_PID};
PID feeder_pid{shooter_test_config::FEEDER_SPEED_PID};
platform::DeltaTimer control_timer{chassis_config::timing::CONTROL_INTERVAL_TIMEOUT_MS};

void resetControllers()
{
    fric_left_pid.reset();
    fric_right_pid.reset();
    feeder_pid.reset();
}

void publishTelemetry(float left_target_rpm,
                      float right_target_rpm,
                      float feeder_target_rpm,
                      float wheel_input,
                      bool feed_allowed,
                      ShooterState state)
{
    using namespace shooter_test_config;
    const float left_meas_rpm =
        static_cast<float>(fric_left.motor.feedback().speed_rpm) * FRIC_LEFT_DIR;
    const float right_meas_rpm =
        static_cast<float>(fric_right.motor.feedback().speed_rpm) * FRIC_RIGHT_DIR;
    const float feeder_meas_rpm =
        static_cast<float>(feeder.motor.feedback().speed_rpm) * FEEDER_DIR;

    const float channels[] = {
        left_target_rpm,                                           // CH0 摩擦轮 1 目标 RPM
        left_meas_rpm,                                             // CH1 摩擦轮 1 实测 RPM
        static_cast<float>(fric_left.motor.feedback().current_raw),// CH2 摩擦轮 1 实测电流 raw
        right_target_rpm,                                          // CH3 摩擦轮 2 目标 RPM
        right_meas_rpm,                                            // CH4 摩擦轮 2 实测 RPM
        static_cast<float>(fric_right.motor.feedback().current_raw),// CH5 摩擦轮 2 实测电流 raw
        feeder_target_rpm,                                         // CH6 拨弹盘目标转子 RPM
        feeder_meas_rpm,                                           // CH7 拨弹盘实测转子 RPM
        static_cast<float>(feeder.motor.feedback().current_raw),   // CH8 拨弹盘实测电流 raw
        wheel_input,                                               // CH9 DT7 ch4 滚轮 [-1, 1]
        feed_allowed ? 1.0f : 0.0f,                                // CH10 拨弹正转许可标志
        static_cast<float>(state)                                  // CH11 状态码（0急停 1待机 2运行 3堵转）
    };
    static_assert(std::size(channels) == Vofa::CHANNEL_COUNT);
    board::vofa().setChannels(0, channels);
}

void updateStatusLed(ShooterState state)
{
    switch (state)
    {
    case ShooterState::Running:
        board::setRgbLed(false, true, false);   // 绿：摩擦轮正常运行
        break;
    case ShooterState::Standby:
        board::setRgbLed(false, false, true);   // 蓝：已解锁待机
        break;
    case ShooterState::JamProtect:
        board::setRgbLed(true, true, false);    // 黄：拨弹盘堵转保护
        break;
    default:
        board::setRgbLed(true, false, false);   // 红：急停或离线/故障
        break;
    }
}
}  // namespace

void appSetup()
{
    if (!board::initBasePeripherals())
    {
        Error_Handler();
        return;
    }

    board::setRgbLed(true, false, false);
}

extern "C" void Chassis_Control_Task(void* argument)
{
    (void)argument;

    auto& can1 = board::can1();
    if (!fric_left.bind(can1) || !fric_right.bind(can1) || !feeder.bind(can1))
    {
        Error_Handler();
        return;
    }

    const bool rx_started = board::remoteUart().startReceive();
    configASSERT(rx_started);

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(chassis_config::timing::CONTROL_PERIOD_MS);
    static_assert(PERIOD_TICKS > 0);
    uint32_t wake_tick = osKernelGetTickCount();

    tuning_input::RemoteLink remote_link;
    SingleThermalGuard left_thermal;
    SingleThermalGuard right_thermal;
    SingleBusTxGuard tx_guard;

    bool stop_confirmed = false;
    float left_cmd_rpm = 0.0f;
    float right_cmd_rpm = 0.0f;
    JamState jam_state = JamState::Normal;
    uint32_t jam_elapsed_ms = 0U;
    uint32_t unjam_elapsed_ms = 0U;
    int16_t last_feeder_cmd = 0;

    for (;;)
    {
        using namespace shooter_test_config;

        (void)can1.recoverIfBusOff();
        const auto rx = board::pollRemote();

        fric_left.updateFeedback();
        fric_right.updateFeedback();
        feeder.updateFeedback();

        const uint32_t now_ms = platform::nowMs();
        const bool remote_online = remote_link.update(
            rx.received_at_ms, rx.interrupted, now_ms, chassis_config::timing::COMMAND_TIMEOUT_MS);

        const bool left_online = fric_left.isOnline(now_ms);
        const bool right_online = fric_right.isOnline(now_ms);
        const bool feeder_online = feeder.isOnline(now_ms);
        const bool left_ready = left_thermal.update(left_online, fric_left.motor.feedback().temperature);
        const bool right_ready = right_thermal.update(right_online, fric_right.motor.feedback().temperature);
        const bool feeder_ready = feeder_online;
        const bool any_over_temp = left_thermal.overTemperature() || right_thermal.overTemperature();
        const bool any_motor_ready = left_ready || right_ready || feeder_ready;
        const bool healthy = remote_online && any_motor_ready && !any_over_temp && !tx_guard.fault();

        const auto& rc = board::remote().getNormalizedRC();
        // 上电或故障恢复后，须先见到健康状态下的急停档帧（s2 上/下档）才允许切中档使能。
        if (!healthy)
        {
            stop_confirmed = false;
        }
        else if (rx.received_at_ms && rc.s2 != DR16Receiver::SW_MID)
        {
            stop_confirmed = true;
        }

        const bool enabled = healthy && stop_confirmed && rc.s2 == DR16Receiver::SW_MID;
        const float dt_s = enabled ? control_timer.step() : 0.0f;
        const float wheel_norm = applyDeadzone(rc.wheel, WHEEL_DEADZONE);

        ShooterState state = ShooterState::EmergencyStop;
        float feeder_target_rpm = 0.0f;
        bool feed_allowed = false;
        int16_t left_cur = 0;
        int16_t right_cur = 0;
        int16_t feeder_cur = 0;

        if (!enabled || dt_s <= 0.0f)
        {
            if (!enabled)
            {
                control_timer.reset();
            }
            resetControllers();
            left_cmd_rpm = 0.0f;
            right_cmd_rpm = 0.0f;
            jam_state = JamState::Normal;
            jam_elapsed_ms = 0U;
            unjam_elapsed_ms = 0U;
            last_feeder_cmd = 0;
            state = ShooterState::EmergencyStop;
        }
        else
        {
            const float left_meas_logical =
                static_cast<float>(fric_left.motor.feedback().speed_rpm) * FRIC_LEFT_DIR;
            const float right_meas_logical =
                static_cast<float>(fric_right.motor.feedback().speed_rpm) * FRIC_RIGHT_DIR;
            const float feeder_meas_logical =
                static_cast<float>(feeder.motor.feedback().speed_rpm) * FEEDER_DIR;

            float fric_goal_rpm = 0.0f;
            if (rc.s1 == DR16Receiver::SW_MID)
            {
                fric_goal_rpm = FRIC_LOW_RPM;
            }
            else if (rc.s1 == DR16Receiver::SW_UP)
            {
                fric_goal_rpm = FRIC_HIGH_RPM;
            }

            if (left_ready)
            {
                left_cmd_rpm = ramp::step(left_cmd_rpm, fric_goal_rpm, FRIC_RAMP_RPM_PER_S, dt_s);
            }
            else
            {
                left_cmd_rpm = 0.0f;
                fric_left_pid.reset();
            }

            if (right_ready)
            {
                right_cmd_rpm = ramp::step(right_cmd_rpm, fric_goal_rpm, FRIC_RAMP_RPM_PER_S, dt_s);
            }
            else
            {
                right_cmd_rpm = 0.0f;
                fric_right_pid.reset();
            }

            if (fric_goal_rpm <= 0.0f)
            {
                // 待机档：在线摩擦轮平缓斜坡停转，拨弹盘禁转并清零堵转状态。
                state = ShooterState::Standby;
                jam_state = JamState::Normal;
                jam_elapsed_ms = 0U;
                unjam_elapsed_ms = 0U;
                feeder_target_rpm = 0.0f;
                feeder_pid.reset();

                if (left_ready)
                {
                    if (left_cmd_rpm <= 0.0f && std::fabs(left_meas_logical) < FRIC_STOPPED_RPM)
                    {
                        fric_left_pid.reset();
                    }
                    else
                    {
                        const float left_out = fric_left_pid.update(
                            left_cmd_rpm * FRIC_LEFT_DIR,
                            static_cast<float>(fric_left.motor.feedback().speed_rpm),
                            dt_s);
                        left_cur = static_cast<int16_t>(std::clamp(left_out, -16384.0f, 16384.0f));
                    }
                }

                if (right_ready)
                {
                    if (right_cmd_rpm <= 0.0f && std::fabs(right_meas_logical) < FRIC_STOPPED_RPM)
                    {
                        fric_right_pid.reset();
                    }
                    else
                    {
                        const float right_out = fric_right_pid.update(
                            right_cmd_rpm * FRIC_RIGHT_DIR,
                            static_cast<float>(fric_right.motor.feedback().speed_rpm),
                            dt_s);
                        right_cur = static_cast<int16_t>(std::clamp(right_out, -16384.0f, 16384.0f));
                    }
                }
            }
            else
            {
                // 运行档：按实际接线独立闭环；两摩擦轮都在时须双轮达速 80% 才允许正拨，
                // 两摩擦轮均未接时允许单测 2006 拨弹，仅接 1 只摩擦轮时禁止正拨防卡弹。
                const float ready_rpm = fric_goal_rpm * FRIC_READY_RATIO;
                const bool both_fric_speed_ok =
                    left_ready && right_ready &&
                    (left_meas_logical >= ready_rpm) && (right_meas_logical >= ready_rpm);
                const bool no_fric_connected = !left_online && !right_online;
                feed_allowed = feeder_ready && (both_fric_speed_ok || no_fric_connected);

                if (left_ready)
                {
                    const float left_out = fric_left_pid.update(
                        left_cmd_rpm * FRIC_LEFT_DIR,
                        static_cast<float>(fric_left.motor.feedback().speed_rpm),
                        dt_s);
                    left_cur = static_cast<int16_t>(std::clamp(left_out, -16384.0f, 16384.0f));
                }

                if (right_ready)
                {
                    const float right_out = fric_right_pid.update(
                        right_cmd_rpm * FRIC_RIGHT_DIR,
                        static_cast<float>(fric_right.motor.feedback().speed_rpm),
                        dt_s);
                    right_cur = static_cast<int16_t>(std::clamp(right_out, -16384.0f, 16384.0f));
                }

                if (!feeder_ready)
                {
                    feeder_pid.reset();
                    jam_state = JamState::Normal;
                    jam_elapsed_ms = 0U;
                    unjam_elapsed_ms = 0U;
                    feeder_target_rpm = 0.0f;
                }
                else
                {
                    // 滚轮回中后解除堵转锁停。
                    if (jam_state == JamState::Latched && wheel_norm == 0.0f)
                    {
                        jam_state = JamState::Normal;
                        jam_elapsed_ms = 0U;
                    }

                    if (jam_state == JamState::UnjamReverse)
                    {
                        feeder_target_rpm = UNJAM_REVERSE_RPM;
                        unjam_elapsed_ms += chassis_config::timing::CONTROL_PERIOD_MS;
                        if (unjam_elapsed_ms >= UNJAM_DURATION_MS)
                        {
                            jam_state = JamState::Latched;
                            unjam_elapsed_ms = 0U;
                            feeder_target_rpm = 0.0f;
                        }
                    }
                    else if (jam_state == JamState::Latched)
                    {
                        feeder_target_rpm = 0.0f;
                    }
                    else
                    {
                        if (wheel_norm > 0.0f)
                        {
                            feeder_target_rpm = feed_allowed ? (wheel_norm * FEEDER_MAX_ROTOR_RPM) : 0.0f;
                        }
                        else if (wheel_norm < 0.0f)
                        {
                            feeder_target_rpm = wheel_norm * FEEDER_REVERSE_MAX_ROTOR_RPM;
                        }

                        // 堵转检测：大电流且转子转速极低持续超限时，触发退弹或锁停保护。
                        const int32_t peak_current = std::max(
                            std::abs(static_cast<int32_t>(feeder.motor.feedback().current_raw)),
                            std::abs(static_cast<int32_t>(last_feeder_cmd)));
                        const bool stalling =
                            std::fabs(feeder_target_rpm) >= JAM_ACTIVE_CMD_RPM &&
                            peak_current >= JAM_CURRENT_RAW &&
                            std::fabs(feeder_meas_logical) < static_cast<float>(JAM_LOW_SPEED_RPM);
                        if (stalling)
                        {
                            jam_elapsed_ms += chassis_config::timing::CONTROL_PERIOD_MS;
                            if (jam_elapsed_ms >= JAM_CONFIRM_MS)
                            {
                                jam_elapsed_ms = 0U;
                                unjam_elapsed_ms = 0U;
                                feeder_pid.reset();
                                if (feeder_target_rpm > 0.0f)
                                {
                                    jam_state = JamState::UnjamReverse;
                                    feeder_target_rpm = UNJAM_REVERSE_RPM;
                                }
                                else
                                {
                                    jam_state = JamState::Latched;
                                    feeder_target_rpm = 0.0f;
                                }
                            }
                        }
                        else
                        {
                            jam_elapsed_ms = 0U;
                        }
                    }

                    const float feeder_out = feeder_pid.update(
                        feeder_target_rpm * FEEDER_DIR,
                        static_cast<float>(feeder.motor.feedback().speed_rpm),
                        dt_s);
                    feeder_cur = static_cast<int16_t>(std::clamp(
                        feeder_out,
                        static_cast<float>(-M2006::MAX_CURRENT_RAW),
                        static_cast<float>(M2006::MAX_CURRENT_RAW)));
                }

                state = (jam_state == JamState::Normal)
                    ? ShooterState::Running
                    : ShooterState::JamProtect;
            }
        }

        auto cmd_frame = fric_left.motor.newFrame();
        bool packed = true;
        packed &= fric_left.motor.writeCurrentTo(cmd_frame, left_cur);
        packed &= fric_right.motor.writeCurrentTo(cmd_frame, right_cur);
        packed &= feeder.motor.writeCurrentTo(cmd_frame, feeder_cur);

        const bool output_active = tx_guard.submit(can1, cmd_frame, packed);
        last_feeder_cmd = output_active ? feeder_cur : 0;
        if (!output_active)
        {
            state = ShooterState::EmergencyStop;
            left_cmd_rpm = 0.0f;
            right_cmd_rpm = 0.0f;
            resetControllers();
        }

        updateStatusLed(state);
        publishTelemetry(left_cmd_rpm, right_cmd_rpm, feeder_target_rpm, rc.wheel, feed_allowed, state);

        wake_tick += PERIOD_TICKS;
        if (osDelayUntil(wake_tick) != osOK)
        {
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
