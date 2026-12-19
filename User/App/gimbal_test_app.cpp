#include "User/App/app_entry.h"
#include "User/App/board.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <numbers>

#include "cmsis_os.h"
#include "main.h"

#include "User/Algorithm/swerve_kinematics.hpp"
#include "User/Config/gimbal_config.hpp"
#include "User/Control/pid.hpp"
#include "User/Control/ramp.hpp"
#include "User/Debug/tuning_input.hpp"
#include "User/Device/DM4310.hpp"
#include "User/Device/DrEmpower.hpp"
#include "User/Device/GM6020.hpp"
#include "User/Platform/time.hpp"

namespace
{
constexpr float DEG_TO_RAD = std::numbers::pi_v<float> / 180.0f;
constexpr float RAD_TO_DEG = 180.0f / std::numbers::pi_v<float>;
constexpr float RPM_TO_RAD_S = 2.0f * std::numbers::pi_v<float> / 60.0f;
constexpr float RAD_S_TO_RPM = 60.0f / (2.0f * std::numbers::pi_v<float>);

enum class GimbalState : uint8_t
{
    EmergencyStop = 0,  // s2 上/下档、遥控断联、三轴全离线或等待急停确认
    Running = 1,        // s2 中档且至少一轴在线受控
    Fault = 2           // 任一轴过温、DM4310 驱动报错或在线轴 CAN 发送异常
};

BspCan& busFor(gimbal_config::CanBus bus)
{
    return bus == gimbal_config::CanBus::Can1 ? board::can1() : board::can2();
}

constexpr bool usesBus(gimbal_config::CanBus bus)
{
    return gimbal_config::pitch::BUS == bus ||
           gimbal_config::yaw::BUS == bus ||
           gimbal_config::roll::BUS == bus;
}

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

// 温和限幅：若锚定起点已落在限位外（例如未标定零位即解锁），拒绝继续向越界方向移动，
// 但允许摇杆平滑拉回 [min_val, max_val]，绝不在解锁瞬间猛冲限位。
float clampTowardLimits(float current, float next, float min_val, float max_val)
{
    const float lower = std::min(current, min_val);
    const float upper = std::max(current, max_val);
    return std::clamp(next, lower, upper);
}

class ThermalGuard
{
public:
    bool update(bool online, uint8_t temp_c)
    {
        if (online && temp_c >= gimbal_config::safety::MOTOR_OVER_TEMP_C)
        {
            latched_ = true;
        }
        else if (online && temp_c <= gimbal_config::safety::MOTOR_TEMP_RECOVER_C)
        {
            latched_ = false;
        }
        return online && !latched_;
    }

    bool overTemperature() const { return latched_; }

private:
    bool latched_ = false;
};

class AxisTxGuard
{
public:
    bool fault() const { return fault_; }

    bool send(ICanBus& bus, const CanFrame& frame)
    {
        using namespace gimbal_config::safety;
        const auto tx = bus.sendLatestFrame(frame);
        if (tx.submitted && !tx.replaced_pending)
        {
            consecutive_failures_ = 0U;
            if (fault_)
            {
                if (++recovery_cycles_ >= CAN_TX_RECOVERY_CYCLES)
                {
                    fault_ = false;
                    recovery_cycles_ = 0U;
                }
            }
            return true;
        }

        recovery_cycles_ = 0U;
        if (consecutive_failures_ < std::numeric_limits<uint32_t>::max())
        {
            ++consecutive_failures_;
        }
        if (consecutive_failures_ >= CAN_TX_FAILURE_LIMIT)
        {
            fault_ = true;
        }
        return false;
    }

private:
    uint32_t consecutive_failures_ = 0U;
    uint32_t recovery_cycles_ = 0U;
    bool fault_ = false;
};

// ============================================================================
// Pitch 轴控制器：大然机器人 PD-01-45D（DrEmpower 通用 CAN 协议）
// 严格遵守每 2 ms 周期最多发送 1 帧 CAN，确保三轴共接 CAN1 时永不占满 3 个硬件邮箱。
// ============================================================================
class PitchAxis
{
public:
    bool bind(ICanBus& bus)
    {
        bus_ = &bus;
        return motor_.hasValidId() && bus.subscribe(motor_.feedbackId(), rx_);
    }

    void updateFeedback()
    {
        CanRxFrame frame{};
        if (!rx_.take(frame))
        {
            return;
        }
        invalid_ = !motor_.parseFeedbackFrame(frame.frame);
        if (!invalid_)
        {
            received_ = true;
            last_rx_ms_ = frame.received_at_ms;
        }
    }

    bool isOnline(uint32_t now_ms) const
    {
        return received_ && !invalid_ &&
               (now_ms - last_rx_ms_ < gimbal_config::timing::FEEDBACK_TIMEOUT_MS);
    }

    bool hasFault(uint32_t now_ms) const
    {
        return isOnline(now_ms) && tx_guard_.fault();
    }

    float measuredLogicalDeg() const
    {
        using namespace gimbal_config::pitch;
        return (motor_.feedback().angle_deg - ZERO_DEG) * static_cast<float>(DIRECTION);
    }

    float targetLogicalDeg() const { return target_logical_deg_; }
    float torqueNm() const { return motor_.feedback().torque_nm; }

    void step(bool active, float stick_norm, float dt_s, uint32_t now_ms)
    {
        using namespace gimbal_config::pitch;
        using namespace gimbal_config::timing;

        if (bus_ == nullptr)
        {
            return;
        }

        const bool online = isOnline(now_ms);
        if (!online)
        {
            closed_loop_active_ = false;
            idle_confirmed_online_ = false;
            anchored_ = false;
            sendOfflineSetupStep(now_ms);
            return;
        }

        // 在线后复位离线初始化状态机，以便热插拔掉线后能立即重发反馈使能。
        setup_step_ = 0U;

        const float measured_deg = measuredLogicalDeg();
        if (!active || tx_guard_.fault())
        {
            anchored_ = false;
            target_logical_deg_ = measured_deg;
            sendIdleIfNeeded(now_ms);
            return;
        }

        idle_confirmed_online_ = false;

        // 从 Idle 切入闭环的第一拍单独发送 ClosedLoop 模式帧并锚定当前角，下一拍起发送角度帧。
        if (!closed_loop_active_)
        {
            target_logical_deg_ = measured_deg;
            anchored_ = true;
            CanFrame tx{};
            if (motor_.makeModeFrame(tx, DrEmpower::Mode::ClosedLoop) &&
                tx_guard_.send(*bus_, tx))
            {
                closed_loop_active_ = true;
            }
            return;
        }

        if (!anchored_)
        {
            target_logical_deg_ = measured_deg;
            anchored_ = true;
        }

        const float next_deg = target_logical_deg_ + stick_norm * STICK_MAX_RATE_DEG_S * dt_s;
        target_logical_deg_ = clampTowardLimits(target_logical_deg_, next_deg, MIN_DEG, MAX_DEG);

        const float physical_deg =
            ZERO_DEG + static_cast<float>(DIRECTION) * target_logical_deg_;
        CanFrame tx{};
        if (motor_.makeAngleAdaptiveFrame(tx, physical_deg, MAX_SPEED_RPM, MAX_TORQUE_NM))
        {
            (void)tx_guard_.send(*bus_, tx);
        }
    }

private:
    // 大然新版固件（>= 240627）上电默认关闭实时状态反馈（22001=0 且不掉电保存）。
    // 离线时分 3 拍依次发 Idle → 反馈周期 → 开启实时反馈，随后每 200 ms 重试一轮。
    void sendOfflineSetupStep(uint32_t now_ms)
    {
        using namespace gimbal_config::pitch;
        using namespace gimbal_config::timing;

        CanFrame tx{};
        bool prepared = false;
        switch (setup_step_)
        {
        case 0U:
            prepared = motor_.makeModeFrame(tx, DrEmpower::Mode::Idle);
            setup_step_ = 1U;
            break;
        case 1U:
            prepared = motor_.makeStateFeedbackRateFrame(tx, STATE_FEEDBACK_RATE_MS);
            setup_step_ = 2U;
            break;
        case 2U:
            prepared = motor_.makeStateFeedbackEnableFrame(tx, true);
            setup_step_ = 3U;
            last_setup_ms_ = now_ms;
            break;
        default:
            if (now_ms - last_setup_ms_ >= PITCH_SETUP_RETRY_MS)
            {
                setup_step_ = 0U;
            }
            return;
        }

        if (prepared)
        {
            (void)tx_guard_.send(*bus_, tx);
        }
    }

    void sendIdleIfNeeded(uint32_t now_ms)
    {
        using namespace gimbal_config::timing;
        const bool need_send = closed_loop_active_ || !idle_confirmed_online_ ||
                               (now_ms - last_idle_tx_ms_ >= PITCH_SETUP_RETRY_MS);
        if (!need_send)
        {
            return;
        }

        CanFrame tx{};
        if (motor_.makeModeFrame(tx, DrEmpower::Mode::Idle) && tx_guard_.send(*bus_, tx))
        {
            closed_loop_active_ = false;
            idle_confirmed_online_ = true;
            last_idle_tx_ms_ = now_ms;
        }
    }

    DrEmpower motor_{gimbal_config::pitch::CAN_ID};
    ICanBus* bus_ = nullptr;
    CanMailbox rx_{};
    AxisTxGuard tx_guard_{};
    bool received_ = false;
    bool invalid_ = false;
    uint32_t last_rx_ms_ = 0U;
    bool closed_loop_active_ = false;
    bool idle_confirmed_online_ = false;
    bool anchored_ = false;
    float target_logical_deg_ = 0.0f;
    uint8_t setup_step_ = 0U;
    uint32_t last_setup_ms_ = 0U;
    uint32_t last_idle_tx_ms_ = 0U;
};

// ============================================================================
// Yaw 轴控制器：大疆 GM6020（角度外环 + 转速内环串级控制）
// ============================================================================
class YawAxis
{
public:
    bool bind(ICanBus& bus)
    {
        bus_ = &bus;
        return motor_.hasValidId() && bus.subscribe(motor_.feedbackId(), rx_);
    }

    void updateFeedback()
    {
        CanRxFrame frame{};
        if (!rx_.take(frame))
        {
            return;
        }
        invalid_ = !motor_.parseFeedbackFrame(frame.frame);
        if (invalid_)
        {
            return;
        }

        constexpr int32_t COUNTS_PER_TURN = 8192;
        constexpr float RAD_PER_COUNT = 2.0f * std::numbers::pi_v<float> / COUNTS_PER_TURN;
        const int32_t angle_raw = static_cast<int32_t>(motor_.feedback().angle_raw);
        if (angle_raw >= COUNTS_PER_TURN)
        {
            invalid_ = true;
            return;
        }

        const int32_t delta = angle_raw - static_cast<int32_t>(gimbal_config::yaw::ZERO_RAW);
        measured_rad_ = wrapAngleRad(
            static_cast<float>(delta) * RAD_PER_COUNT *
            static_cast<float>(gimbal_config::yaw::DIRECTION));
        received_ = true;
        last_rx_ms_ = frame.received_at_ms;
    }

    bool isOnline(uint32_t now_ms) const
    {
        return received_ && !invalid_ &&
               (now_ms - last_rx_ms_ < gimbal_config::timing::FEEDBACK_TIMEOUT_MS);
    }

    void updateHealth(uint32_t now_ms)
    {
        ready_ = thermal_.update(isOnline(now_ms), motor_.feedback().temperature);
    }

    bool isReady() const { return ready_; }

    bool hasFault(uint32_t now_ms) const
    {
        return thermal_.overTemperature() || (isOnline(now_ms) && tx_guard_.fault());
    }

    float measuredLogicalDeg() const { return measured_rad_ * RAD_TO_DEG; }
    float targetLogicalDeg() const { return target_rad_ * RAD_TO_DEG; }
    uint16_t angleRaw() const { return motor_.feedback().angle_raw; }

    void step(bool active, float stick_ccw_norm, float dt_s, uint32_t now_ms)
    {
        using namespace gimbal_config::yaw;

        if (bus_ == nullptr)
        {
            return;
        }

        int16_t current_cmd = 0;
        const bool online = isOnline(now_ms);
        if (!active || !ready_ || !online || tx_guard_.fault())
        {
            angle_pid_.reset();
            speed_pid_.reset();
            anchored_ = false;
            target_rad_ = online ? measured_rad_ : 0.0f;
        }
        else
        {
            if (!anchored_)
            {
                target_rad_ = measured_rad_;
                anchored_ = true;
            }

            const float delta_rad = stick_ccw_norm * (STICK_MAX_RATE_DEG_S * DEG_TO_RAD) * dt_s;
            if constexpr (ENABLE_ANGLE_LIMIT)
            {
                target_rad_ = clampTowardLimits(
                    target_rad_, target_rad_ + delta_rad,
                    MIN_DEG * DEG_TO_RAD, MAX_DEG * DEG_TO_RAD);
            }
            else
            {
                target_rad_ = wrapAngleRad(target_rad_ + delta_rad);
            }

            const float angle_error_rad = wrapAngleRad(target_rad_ - measured_rad_);
            const float feedback_omega_rad_s =
                static_cast<float>(motor_.feedback().speed_rpm) * RPM_TO_RAD_S *
                static_cast<float>(DIRECTION);
            const float target_omega_rad_s =
                angle_pid_.updateWithFeedbackRate(angle_error_rad, feedback_omega_rad_s, dt_s);
            const float target_rpm =
                target_omega_rad_s * RAD_S_TO_RPM * static_cast<float>(DIRECTION);
            const float current_out = speed_pid_.update(
                target_rpm, static_cast<float>(motor_.feedback().speed_rpm), dt_s);
            current_cmd = static_cast<int16_t>(std::clamp(current_out, -16384.0f, 16384.0f));
        }

        CanFrame tx = motor_.newFrame();
        if (motor_.writeCurrentTo(tx, current_cmd))
        {
            if (!tx_guard_.send(*bus_, tx))
            {
                angle_pid_.reset();
                speed_pid_.reset();
                anchored_ = false;
            }
        }
    }

private:
    GM6020 motor_{gimbal_config::yaw::MOTOR_ID};
    ICanBus* bus_ = nullptr;
    CanMailbox rx_{};
    PID angle_pid_{gimbal_config::yaw::ANGLE_PID};
    PID speed_pid_{gimbal_config::yaw::SPEED_PID};
    ThermalGuard thermal_{};
    AxisTxGuard tx_guard_{};
    bool received_ = false;
    bool invalid_ = false;
    bool ready_ = false;
    bool anchored_ = false;
    uint32_t last_rx_ms_ = 0U;
    float measured_rad_ = 0.0f;
    float target_rad_ = 0.0f;
};

// ============================================================================
// Roll 折叠轴控制器：达妙 DM4310（驱动四连杆曲柄立正 / 折叠，全程主动保持）
// 与机械结构完全解耦：仅通过 gimbal_config::roll 的曲柄角标定常量映射折叠与立正位姿。
// ============================================================================
class FoldRollAxis
{
public:
    bool bind(ICanBus& bus)
    {
        bus_ = &bus;
        return motor_.validConfig() && bus.subscribe(motor_.feedbackId(), rx_);
    }

    void updateFeedback()
    {
        CanRxFrame frame{};
        if (!rx_.take(frame))
        {
            return;
        }
        // DM4310 参数读写应答与状态反馈共用 master_id，先截留应答帧，防止污染角度反馈。
        DM4310::ParamReply reply{};
        if (motor_.parseParamReplyFrame(frame.frame, reply))
        {
            if (reply.reg == DM4310::Reg::CtrlMode &&
                reply.raw == static_cast<uint32_t>(DM4310::modeCode(gimbal_config::roll::MOTOR.mode)))
            {
                mode_synced_ = true;
            }
            return;
        }

        invalid_ = !motor_.parseFeedbackFrame(frame.frame);
        if (!invalid_)
        {
            received_ = true;
            status_ = motor_.feedback().status;
            last_rx_ms_ = frame.received_at_ms;
        }
    }

    bool isOnline(uint32_t now_ms) const
    {
        return received_ && !invalid_ &&
               (now_ms - last_rx_ms_ < gimbal_config::timing::FEEDBACK_TIMEOUT_MS);
    }

    void updateHealth(uint32_t now_ms)
    {
        const bool online = isOnline(now_ms);
        const uint8_t peak_temp_c = std::max(
            motor_.feedback().mos_temperature_c,
            motor_.feedback().rotor_temperature_c);
        ready_ = thermal_.update(online, peak_temp_c) && !DM4310::isFaultStatus(status_);
    }

    bool isReady() const { return ready_; }

    bool hasFault(uint32_t now_ms) const
    {
        const bool online = isOnline(now_ms);
        const bool driver_fault = online && DM4310::isFaultStatus(status_);
        return thermal_.overTemperature() || driver_fault || (online && tx_guard_.fault());
    }

    bool isRamping() const { return ramping_; }
    uint8_t status() const { return received_ ? status_ : 0xFFU; }
    float measuredMotorDeg() const
    {
        return motor_.feedback().position_rad * RAD_TO_DEG *
               static_cast<float>(gimbal_config::roll::DIRECTION);
    }
    float targetMotorDeg() const { return cmd_deg_; }
    float torqueNm() const { return motor_.feedback().torque_nm; }

    void step(bool active, uint8_t s1, float dt_s, uint32_t now_ms)
    {
        using namespace gimbal_config::roll;
        using namespace gimbal_config::timing;

        if (bus_ == nullptr)
        {
            return;
        }

        const bool online = isOnline(now_ms);
        if (!online)
        {
            anchored_ = false;
            ramping_ = false;
            mode_synced_ = false;
            cmd_deg_ = 0.0f;

            // 离线时每 200 ms 穿插 1 拍 0x7FF 写 CTRL_MODE（仅写 RAM 不磨损 Flash），
            // 其余节拍发 Disable 轮询状态：即使现场电机此前处于 MIT 模式，插线即自动切入配置模式。
            if (!mode_tx_sent_ || (now_ms - last_mode_tx_ms_ >= ROLL_MODE_SYNC_RETRY_MS))
            {
                CanFrame tx{};
                if (motor_.makeWriteModeFrame(tx, MOTOR.mode))
                {
                    (void)tx_guard_.send(*bus_, tx);
                }
                mode_tx_sent_ = true;
                last_mode_tx_ms_ = now_ms;
                return;
            }

            sendAction(DM4310::Action::Disable);
            return;
        }

        mode_tx_sent_ = false;
        const float measured_deg = measuredMotorDeg();

        // 失能、故障或未就绪时统一发 Disable：既保安全又触发 DM4310 状态回包，
        // 方便急停态手掰连杆时在 VOFA CH7 实时读取曲柄角度完成标定。
        if (!active || !ready_ || tx_guard_.fault())
        {
            anchored_ = false;
            ramping_ = false;
            cmd_deg_ = measured_deg;
            sendAction(DM4310::Action::Disable);
            return;
        }

        if (status_ == static_cast<uint8_t>(DM4310::Status::Disabled))
        {
            anchored_ = false;
            ramping_ = false;
            cmd_deg_ = measured_deg;
            sendAction(DM4310::Action::Enable);
            return;
        }

        if (!anchored_)
        {
            cmd_deg_ = measured_deg;
            anchored_ = true;
        }

        float goal_deg = cmd_deg_;
        if (s1 == DR16Receiver::SW_UP)
        {
            goal_deg = UPRIGHT_MOTOR_DEG;
        }
        else if (s1 == DR16Receiver::SW_DOWN)
        {
            goal_deg = FOLDED_MOTOR_DEG;
        }

        cmd_deg_ = ramp::step(cmd_deg_, goal_deg, RAMP_DEG_S, dt_s);
        ramping_ = std::fabs(goal_deg - cmd_deg_) > 0.5f;

        const float physical_rad = std::clamp(
            cmd_deg_ * static_cast<float>(DIRECTION) * DEG_TO_RAD,
            -MOTOR.p_max_rad, MOTOR.p_max_rad);

        CanFrame tx{};
        bool packed = false;
        switch (MOTOR.mode)
        {
        case DM4310::Mode::PositionVelocity:
            packed = motor_.makePositionVelocityFrame(tx, physical_rad, POS_VEL_SPEED_LIMIT_RAD_S);
            break;
        case DM4310::Mode::PositionForce:
            packed = motor_.makePositionForceFrame(
                tx, physical_rad, POS_VEL_SPEED_LIMIT_RAD_S, POS_FORCE_CURRENT_FRACTION);
            break;
        case DM4310::Mode::Mit:
            packed = motor_.makeMitFrame(tx, {
                .position_rad = physical_rad,
                .velocity_rad_s = 0.0f,
                .kp = MIT_KP,
                .kd = MIT_KD,
                .torque_nm = 0.0f
            });
            break;
        default:
            packed = false;
            break;
        }

        if (packed)
        {
            (void)tx_guard_.send(*bus_, tx);
        }
    }

private:
    void sendAction(DM4310::Action action)
    {
        CanFrame tx{};
        if (motor_.makeActionFrame(tx, action))
        {
            (void)tx_guard_.send(*bus_, tx);
        }
    }

    DM4310 motor_{gimbal_config::roll::MOTOR};
    ICanBus* bus_ = nullptr;
    CanMailbox rx_{};
    ThermalGuard thermal_{};
    AxisTxGuard tx_guard_{};
    bool received_ = false;
    bool invalid_ = false;
    bool ready_ = false;
    bool anchored_ = false;
    bool ramping_ = false;
    bool mode_synced_ = false;
    bool mode_tx_sent_ = false;
    uint8_t status_ = 0xFFU;
    uint32_t last_rx_ms_ = 0U;
    uint32_t last_mode_tx_ms_ = 0U;
    float cmd_deg_ = 0.0f;
};

PitchAxis pitch_axis{};
YawAxis yaw_axis{};
FoldRollAxis roll_axis{};
platform::DeltaTimer control_timer{gimbal_config::timing::CONTROL_INTERVAL_TIMEOUT_MS};

void updateStatusLed(GimbalState state, bool roll_ramping)
{
    switch (state)
    {
    case GimbalState::Running:
        if (roll_ramping)
        {
            board::setRgbLed(false, false, true);   // 蓝：Roll 折叠轴正在斜坡翻转
        }
        else
        {
            board::setRgbLed(false, true, false);   // 绿：三轴正常受控保持
        }
        break;
    case GimbalState::Fault:
        board::setRgbLed(true, true, false);        // 黄：过温 / DM4310 报错 / 发送故障
        break;
    default:
        board::setRgbLed(true, false, false);       // 红：急停 / 遥控断联 / 全轴离线
        break;
    }
}

void publishTelemetry(uint8_t online_mask, GimbalState state)
{
    const float channels[] = {
        pitch_axis.targetLogicalDeg(),              // CH0  Pitch 目标逻辑角 (°)
        pitch_axis.measuredLogicalDeg(),            // CH1  Pitch 实测逻辑角 (°)
        pitch_axis.torqueNm(),                      // CH2  Pitch 实测力矩 (Nm)
        yaw_axis.targetLogicalDeg(),                // CH3  Yaw 目标逻辑角 (°)
        yaw_axis.measuredLogicalDeg(),              // CH4  Yaw 实测逻辑角 (°)
        static_cast<float>(yaw_axis.angleRaw()),    // CH5  Yaw GM6020 编码器 raw (0~8191)
        roll_axis.targetMotorDeg(),                 // CH6  Roll 目标曲柄电机角 (°)
        roll_axis.measuredMotorDeg(),               // CH7  Roll 实测曲柄电机角 (°)
        roll_axis.torqueNm(),                       // CH8  Roll 实测力矩 (Nm)
        static_cast<float>(online_mask),            // CH9  在线掩码 (bit0=Pitch bit1=Yaw bit2=Roll)
        static_cast<float>(roll_axis.status()),     // CH10 Roll DM4310 状态码 (255待联 0失能 1使能 >1错)
        static_cast<float>(state)                   // CH11 云台状态 (0急停 1运行 2故障)
    };
    static_assert(std::size(channels) == Vofa::CHANNEL_COUNT);
    board::vofa().setChannels(0, channels);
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

extern "C" void Gimbal_Control_Task(void* argument)
{
    (void)argument;

    if (!pitch_axis.bind(busFor(gimbal_config::pitch::BUS)) ||
        !yaw_axis.bind(busFor(gimbal_config::yaw::BUS)) ||
        !roll_axis.bind(busFor(gimbal_config::roll::BUS)))
    {
        Error_Handler();
        return;
    }

    const bool rx_started = board::remoteUart().startReceive();
    configASSERT(rx_started);

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(gimbal_config::timing::CONTROL_PERIOD_MS);
    static_assert(PERIOD_TICKS > 0);
    uint32_t wake_tick = osKernelGetTickCount();

    tuning_input::RemoteLink remote_link;
    bool stop_confirmed = false;

    for (;;)
    {
        if constexpr (usesBus(gimbal_config::CanBus::Can1))
        {
            (void)board::can1().recoverIfBusOff();
        }
        if constexpr (usesBus(gimbal_config::CanBus::Can2))
        {
            (void)board::can2().recoverIfBusOff();
        }

        const auto rx = board::pollRemote();

        pitch_axis.updateFeedback();
        yaw_axis.updateFeedback();
        roll_axis.updateFeedback();

        const uint32_t now_ms = platform::nowMs();
        const bool remote_online = remote_link.update(
            rx.received_at_ms, rx.interrupted, now_ms, gimbal_config::timing::COMMAND_TIMEOUT_MS);

        yaw_axis.updateHealth(now_ms);
        roll_axis.updateHealth(now_ms);

        const bool pitch_online = pitch_axis.isOnline(now_ms);
        const bool yaw_online = yaw_axis.isOnline(now_ms);
        const bool roll_online = roll_axis.isOnline(now_ms);
        const uint8_t online_mask = static_cast<uint8_t>(
            (pitch_online ? 1U : 0U) |
            (yaw_online ? 2U : 0U) |
            (roll_online ? 4U : 0U));

        const bool any_axis_ready = pitch_online || yaw_axis.isReady() || roll_axis.isReady();
        const bool any_fault = pitch_axis.hasFault(now_ms) ||
                               yaw_axis.hasFault(now_ms) ||
                               roll_axis.hasFault(now_ms);
        const bool healthy = remote_online && any_axis_ready && !any_fault;

        const auto& rc = board::remote().getNormalizedRC();
        // 上电或故障恢复后，须先在健康状态下见到急停档帧（s2 上/下档）才允许切中档解锁。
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
        if (!enabled)
        {
            control_timer.reset();
        }

        const bool active = enabled && dt_s > 0.0f;
        const float pitch_stick = applyDeadzone(rc.right_y, gimbal_config::remote::STICK_DEADZONE);
        const float yaw_stick_ccw = applyDeadzone(-rc.right_x, gimbal_config::remote::STICK_DEADZONE);

        pitch_axis.step(active, pitch_stick, dt_s, now_ms);
        yaw_axis.step(active, yaw_stick_ccw, dt_s, now_ms);
        roll_axis.step(active, rc.s1, dt_s, now_ms);

        const bool fault_after_tx = any_fault ||
                                    pitch_axis.hasFault(now_ms) ||
                                    yaw_axis.hasFault(now_ms) ||
                                    roll_axis.hasFault(now_ms);

        GimbalState state = GimbalState::EmergencyStop;
        if (fault_after_tx)
        {
            state = GimbalState::Fault;
        }
        else if (enabled)
        {
            state = GimbalState::Running;
        }

        updateStatusLed(state, active && roll_axis.isRamping());
        publishTelemetry(online_mask, state);

        wake_tick += PERIOD_TICKS;
        if (osDelayUntil(wake_tick) != osOK)
        {
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
