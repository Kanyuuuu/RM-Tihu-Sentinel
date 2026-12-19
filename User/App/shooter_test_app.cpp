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

#include "User/Config/shooter_config.hpp"
#include "User/Control/pid.hpp"
#include "User/Control/ramp.hpp"
#include "User/Debug/tuning_input.hpp"
#include "User/Device/M2006.hpp"
#include "User/Device/M3508.hpp"
#include "User/Platform/delta_timer.hpp"
#include "User/Platform/time.hpp"

namespace
{
BspCan& busFor(shooter_config::CanBus bus)
{
    return bus == shooter_config::CanBus::Can1 ? board::can1() : board::can2();
}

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
               (now_ms - last_rx_ms < shooter_config::timing::FEEDBACK_TIMEOUT_MS);
    }
};

class SingleThermalGuard
{
public:
    bool update(bool online, uint8_t temp_c)
    {
        if (online && temp_c >= shooter_config::safety::MOTOR_OVER_TEMP_C)
        {
            latched_ = true;
        }
        else if (online && temp_c <= shooter_config::safety::MOTOR_TEMP_RECOVER_C)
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
        using namespace shooter_config::safety;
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

MotorChannel<M3508> fric_left{shooter_config::motors::FRIC_LEFT_ID};
MotorChannel<M3508> fric_right{shooter_config::motors::FRIC_RIGHT_ID};
MotorChannel<M2006> feeder{shooter_config::motors::FEEDER_ID};

PID fric_left_pid{shooter_config::friction::SPEED_PID};
PID fric_right_pid{shooter_config::friction::SPEED_PID};
PID feeder_pid{shooter_config::feeder::SPEED_PID};
platform::DeltaTimer control_timer{shooter_config::timing::CONTROL_INTERVAL_TIMEOUT_MS};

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
    using namespace shooter_config::motors;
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

extern "C" void Shooter_Control_Task(void* argument)
{
    (void)argument;

    auto& can = busFor(shooter_config::motors::BUS);
    if (!fric_left.bind(can) || !fric_right.bind(can) || !feeder.bind(can))
    {
        Error_Handler();
        return;
    }

    const bool rx_started = board::remoteUart().startReceive();
    configASSERT(rx_started);

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(shooter_config::timing::CONTROL_PERIOD_MS);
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
        namespace cfg = shooter_config;

        (void)can.recoverIfBusOff();
        const auto rx = board::pollRemote();

        fric_left.updateFeedback();
        fric_right.updateFeedback();
        feeder.updateFeedback();

        const uint32_t now_ms = platform::nowMs();
        const bool remote_online = remote_link.update(
            rx.received_at_ms, rx.interrupted, now_ms, cfg::timing::COMMAND_TIMEOUT_MS);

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
        const float wheel_norm = applyDeadzone(rc.wheel, cfg::feeder::WHEEL_DEADZONE);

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
                static_cast<float>(fric_left.motor.feedback().speed_rpm) * cfg::motors::FRIC_LEFT_DIR;
            const float right_meas_logical =
                static_cast<float>(fric_right.motor.feedback().speed_rpm) * cfg::motors::FRIC_RIGHT_DIR;
            const float feeder_meas_logical =
                static_cast<float>(feeder.motor.feedback().speed_rpm) * cfg::motors::FEEDER_DIR;

            float fric_goal_rpm = 0.0f;
            if (rc.s1 == DR16Receiver::SW_MID)
            {
                fric_goal_rpm = cfg::friction::LOW_RPM;
            }
            else if (rc.s1 == DR16Receiver::SW_UP)
            {
                fric_goal_rpm = cfg::friction::HIGH_RPM;
            }

            if (left_ready)
            {
                left_cmd_rpm = ramp::step(left_cmd_rpm, fric_goal_rpm, cfg::friction::RAMP_RPM_PER_S, dt_s);
            }
            else
            {
                left_cmd_rpm = 0.0f;
                fric_left_pid.reset();
            }

            if (right_ready)
            {
                right_cmd_rpm = ramp::step(right_cmd_rpm, fric_goal_rpm, cfg::friction::RAMP_RPM_PER_S, dt_s);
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
                    if (left_cmd_rpm <= 0.0f && std::fabs(left_meas_logical) < cfg::friction::STOPPED_RPM)
                    {
                        fric_left_pid.reset();
                    }
                    else
                    {
                        const float left_out = fric_left_pid.update(
                            left_cmd_rpm * cfg::motors::FRIC_LEFT_DIR,
                            static_cast<float>(fric_left.motor.feedback().speed_rpm),
                            dt_s);
                        left_cur = static_cast<int16_t>(std::clamp(left_out, -16384.0f, 16384.0f));
                    }
                }

                if (right_ready)
                {
                    if (right_cmd_rpm <= 0.0f && std::fabs(right_meas_logical) < cfg::friction::STOPPED_RPM)
                    {
                        fric_right_pid.reset();
                    }
                    else
                    {
                        const float right_out = fric_right_pid.update(
                            right_cmd_rpm * cfg::motors::FRIC_RIGHT_DIR,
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
                const float ready_rpm = fric_goal_rpm * cfg::friction::READY_RATIO;
                const bool both_fric_speed_ok =
                    left_ready && right_ready &&
                    (left_meas_logical >= ready_rpm) && (right_meas_logical >= ready_rpm);
                const bool no_fric_connected = !left_online && !right_online;
                feed_allowed = feeder_ready && (both_fric_speed_ok || no_fric_connected);

                if (left_ready)
                {
                    const float left_out = fric_left_pid.update(
                        left_cmd_rpm * cfg::motors::FRIC_LEFT_DIR,
                        static_cast<float>(fric_left.motor.feedback().speed_rpm),
                        dt_s);
                    left_cur = static_cast<int16_t>(std::clamp(left_out, -16384.0f, 16384.0f));
                }

                if (right_ready)
                {
                    const float right_out = fric_right_pid.update(
                        right_cmd_rpm * cfg::motors::FRIC_RIGHT_DIR,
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
                        feeder_target_rpm = cfg::jam::UNJAM_REVERSE_RPM;
                        unjam_elapsed_ms += cfg::timing::CONTROL_PERIOD_MS;
                        if (unjam_elapsed_ms >= cfg::jam::UNJAM_DURATION_MS)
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
                            feeder_target_rpm = feed_allowed ? (wheel_norm * cfg::feeder::MAX_ROTOR_RPM) : 0.0f;
                        }
                        else if (wheel_norm < 0.0f)
                        {
                            feeder_target_rpm = wheel_norm * cfg::feeder::REVERSE_MAX_ROTOR_RPM;
                        }

                        // 堵转检测：大电流且转子转速极低持续超限时，触发退弹或锁停保护。
                        const int32_t peak_current = std::max(
                            std::abs(static_cast<int32_t>(feeder.motor.feedback().current_raw)),
                            std::abs(static_cast<int32_t>(last_feeder_cmd)));
                        const bool stalling =
                            std::fabs(feeder_target_rpm) >= cfg::jam::ACTIVE_CMD_RPM &&
                            peak_current >= cfg::jam::CURRENT_RAW &&
                            std::fabs(feeder_meas_logical) < static_cast<float>(cfg::jam::LOW_SPEED_RPM);
                        if (stalling)
                        {
                            jam_elapsed_ms += cfg::timing::CONTROL_PERIOD_MS;
                            if (jam_elapsed_ms >= cfg::jam::CONFIRM_MS)
                            {
                                jam_elapsed_ms = 0U;
                                unjam_elapsed_ms = 0U;
                                feeder_pid.reset();
                                if (feeder_target_rpm > 0.0f)
                                {
                                    jam_state = JamState::UnjamReverse;
                                    feeder_target_rpm = cfg::jam::UNJAM_REVERSE_RPM;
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
                        feeder_target_rpm * cfg::motors::FEEDER_DIR,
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

        const bool output_active = tx_guard.submit(can, cmd_frame, packed);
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
