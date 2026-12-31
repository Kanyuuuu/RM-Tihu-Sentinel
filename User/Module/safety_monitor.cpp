#include "User/Module/safety_monitor.hpp"

#include <algorithm>
#include <cmath>

namespace
{
// 大疆开发板 C 型官方开机三音参数（每音 300 ms，总长 0.9 s）。
constexpr float DJI_STARTUP_NOTES_HZ[3] = {391.85f, 439.95f, 654.88f};
constexpr uint32_t DJI_STARTUP_NOTE_MS = 300U;
constexpr uint32_t DJI_STARTUP_TOTAL_MS = DJI_STARTUP_NOTE_MS * 3U;

// IMU 首次标定完成短提示音。
constexpr float IMU_READY_CHIME_HZ = 880.0f;
constexpr uint32_t IMU_READY_CHIME_MS = 120U;

// 单轮故障报警节奏总长（ms），按 alarm_burst_limit 播完自动停止。
constexpr uint32_t ALARM_BURST_PERIOD_MS = 900U;

constexpr uint32_t FAST_BLINK_HALF_MS = 100U;
constexpr uint32_t SLOW_BLINK_HALF_MS = 400U;

bool isHeartbeatAlive(const TaskHeartbeat& hb, uint32_t now_ms, uint32_t timeout_ms)
{
    return hb.seen && ((now_ms - hb.last_ms) < timeout_ms);
}

float evaluateFaultBurstFreqHz(SystemState alarm_state, uint32_t phase_ms)
{
    switch (alarm_state)
    {
    case SystemState::OverTemp:
        // 过温：急促三短鸣（100 ms 响 / 100 ms 停 × 3）
        if ((phase_ms < 100U) ||
            (phase_ms >= 200U && phase_ms < 300U) ||
            (phase_ms >= 400U && phase_ms < 500U))
        {
            return 3000.0f;
        }
        return 0.0f;

    case SystemState::MotorOrCanFault:
        // 电机离线 / Bus-Off：双短鸣（120 ms 响 / 120 ms 停 × 2）
        if ((phase_ms < 120U) ||
            (phase_ms >= 240U && phase_ms < 360U))
        {
            return 2400.0f;
        }
        return 0.0f;

    case SystemState::ImuFault:
        // IMU 故障：单长鸣（400 ms 响 / 500 ms 停）
        return (phase_ms < 400U) ? 1600.0f : 0.0f;

    default:
        return 0.0f;
    }
}
}  // namespace

SafetyMonitor::SafetyMonitor(const SafetyMonitorConfig& config)
    : config_(config),
      buzzer_enabled_(config.buzzer_enabled_by_default)
{
}

void SafetyMonitor::applyCommand(const SafetyCommand& cmd)
{
    switch (cmd.type)
    {
    case SafetyCommandType::SilenceCurrent:
        audio_mode_ = AudioMode::Idle;
        audio_elapsed_ms_ = 0U;
        imu_ready_chime_pending_ = false;
        acknowledged_fault_rank_ = std::max(acknowledged_fault_rank_, current_fault_rank_);
        break;

    case SafetyCommandType::ToggleBuzzerMute:
        buzzer_enabled_ = !buzzer_enabled_;
        if (!buzzer_enabled_)
        {
            audio_mode_ = AudioMode::Idle;
            audio_elapsed_ms_ = 0U;
            imu_ready_chime_pending_ = false;
        }
        break;

    case SafetyCommandType::SetBuzzerEnabled:
        buzzer_enabled_ = cmd.flag;
        if (!buzzer_enabled_)
        {
            audio_mode_ = AudioMode::Idle;
            audio_elapsed_ms_ = 0U;
            imu_ready_chime_pending_ = false;
        }
        break;

    default:
        break;
    }
}

SystemState SafetyMonitor::resolveSystemState(const SystemHealthSnapshot& snapshot)
{
    if (snapshot.chassis_status_valid && snapshot.motor_over_temp)
    {
        return SystemState::OverTemp;
    }
    if (snapshot.can_bus_off || snapshot.can_tx_fault ||
        !snapshot.chassis_status_valid ||
        !snapshot.all_motors_online)
    {
        return SystemState::MotorOrCanFault;
    }
    if (snapshot.imu_health == ImuHealth::InitFailed ||
        snapshot.imu_health == ImuHealth::Fault)
    {
        return SystemState::ImuFault;
    }
    if (snapshot.imu_health == ImuHealth::Calibrating)
    {
        return SystemState::ImuCalibrating;
    }
    if (!snapshot.remote_online)
    {
        if (snapshot.chassis_active && snapshot.auto_nav_active)
        {
            return snapshot.auto_nav_rx_error
                ? SystemState::AutoNavInvalid
                : SystemState::AutoNavActive;
        }
        return SystemState::RemoteOffline;
    }
    if (snapshot.auto_handover_latched)
    {
        if (!snapshot.chassis_active || !snapshot.auto_nav_active || snapshot.auto_nav_rx_error)
        {
            return SystemState::AutoNavInvalid;
        }
        return SystemState::AutoNavActive;
    }
    return snapshot.chassis_active ? SystemState::Active : SystemState::Standby;
}

uint8_t SafetyMonitor::faultRank(SystemState state)
{
    switch (state)
    {
    case SystemState::OverTemp:
        return 3U;
    case SystemState::MotorOrCanFault:
        return 2U;
    case SystemState::ImuFault:
        return 1U;
    default:
        return 0U;
    }
}

RgbState SafetyMonitor::computeLed(SystemState state, uint32_t elapsed_ms)
{
    const bool fast_on = ((elapsed_ms / FAST_BLINK_HALF_MS) % 2U) == 0U;
    const bool slow_on = ((elapsed_ms / SLOW_BLINK_HALF_MS) % 2U) == 0U;

    switch (state)
    {
    case SystemState::OverTemp:
        return {fast_on, false, false};           // 红灯快闪
    case SystemState::MotorOrCanFault:
        return {slow_on, false, false};           // 红灯慢闪
    case SystemState::ImuFault:
        return {fast_on, false, fast_on};         // 紫灯快闪
    case SystemState::ImuCalibrating:
        return {false, false, slow_on};           // 蓝灯慢闪
    case SystemState::RemoteOffline:
        return {slow_on, slow_on, false};         // 黄灯慢闪
    case SystemState::AutoNavInvalid:
        return {true, false, false};              // 红灯常亮（自动命令无效/超时/解析错误，无报警音）
    case SystemState::AutoNavActive:
        return {false, true, true};               // 青灯常亮（上位机接管运行）
    case SystemState::Standby:
        return {false, slow_on, false};           // 绿灯慢闪
    case SystemState::Active:
        return {false, true, false};              // 绿灯常亮
    }
    return {};
}

float SafetyMonitor::evaluateAudioFreqHz(uint32_t dt_ms)
{
    if (!buzzer_enabled_)
    {
        audio_mode_ = AudioMode::Idle;
        audio_elapsed_ms_ = 0U;
        return 0.0f;
    }

    switch (audio_mode_)
    {
    case AudioMode::Idle:
        return 0.0f;

    case AudioMode::Startup:
    {
        audio_elapsed_ms_ += dt_ms;
        if (audio_elapsed_ms_ >= DJI_STARTUP_TOTAL_MS)
        {
            audio_mode_ = AudioMode::Idle;
            audio_elapsed_ms_ = 0U;
            return 0.0f;
        }
        const uint32_t note_index = audio_elapsed_ms_ / DJI_STARTUP_NOTE_MS;
        return DJI_STARTUP_NOTES_HZ[note_index];
    }

    case AudioMode::ImuReadyChime:
        audio_elapsed_ms_ += dt_ms;
        if (audio_elapsed_ms_ >= IMU_READY_CHIME_MS)
        {
            audio_mode_ = AudioMode::Idle;
            audio_elapsed_ms_ = 0U;
            return 0.0f;
        }
        return IMU_READY_CHIME_HZ;

    case AudioMode::FaultAlarm:
    {
        if (config_.alarm_burst_limit == 0U)
        {
            audio_mode_ = AudioMode::Idle;
            audio_elapsed_ms_ = 0U;
            return 0.0f;
        }
        audio_elapsed_ms_ += dt_ms;
        const uint32_t total_ms =
            static_cast<uint32_t>(config_.alarm_burst_limit) * ALARM_BURST_PERIOD_MS;
        if (audio_elapsed_ms_ >= total_ms)
        {
            audio_mode_ = AudioMode::Idle;
            audio_elapsed_ms_ = 0U;
            return 0.0f;
        }
        return evaluateFaultBurstFreqHz(
            active_alarm_state_, audio_elapsed_ms_ % ALARM_BURST_PERIOD_MS);
    }
    }

    return 0.0f;
}

SafetyMonitorOutput SafetyMonitor::update(const SystemHealthSnapshot& snapshot, uint32_t now_ms)
{
    uint32_t dt_ms = 0U;
    if (!initialized_)
    {
        initialized_ = true;
        start_ms_ = now_ms;
        last_ms_ = now_ms;
    }
    else
    {
        dt_ms = std::min<uint32_t>(now_ms - last_ms_, 1000U);
        last_ms_ = now_ms;
    }

    const uint32_t uptime_ms = now_ms - start_ms_;
    const bool tasks_alive =
        isHeartbeatAlive(snapshot.chassis_hb, now_ms, config_.task_heartbeat_timeout_ms) &&
        isHeartbeatAlive(snapshot.imu_hb, now_ms, config_.task_heartbeat_timeout_ms) &&
        isHeartbeatAlive(snapshot.comm_hb, now_ms, config_.task_heartbeat_timeout_ms);
    const bool in_grace = uptime_ms < config_.startup_grace_ms;

    const SystemState state = resolveSystemState(snapshot);
    const uint8_t rank = faultRank(state);
    current_fault_rank_ = rank;

    // 故障彻底恢复或降级时刷新已确认等级；恢复后下次新故障允许重新提醒。
    if (rank < acknowledged_fault_rank_)
    {
        acknowledged_fault_rank_ = rank;
    }
    if (rank == 0U && audio_mode_ == AudioMode::FaultAlarm)
    {
        audio_mode_ = AudioMode::Idle;
        audio_elapsed_ms_ = 0U;
    }

    // IMU 首次标定完成时挂起短提示音（不打断开机音效）。
    if (snapshot.imu_health == ImuHealth::Ready && !imu_ever_ready_)
    {
        imu_ever_ready_ = true;
        imu_ready_chime_pending_ = true;
    }

    // 先推进当前播放进度；若开机音刚好在本拍结束，下面即可无缝衔接故障提醒或就绪提示。
    float freq_hz = evaluateAudioFreqHz(dt_ms);

    if (audio_mode_ != AudioMode::Startup)
    {
        if (rank > acknowledged_fault_rank_)
        {
            acknowledged_fault_rank_ = rank;
            if (buzzer_enabled_ && config_.alarm_burst_limit > 0U)
            {
                audio_mode_ = AudioMode::FaultAlarm;
                active_alarm_state_ = state;
                audio_elapsed_ms_ = 0U;
                freq_hz = evaluateAudioFreqHz(0U);
            }
        }
        else if (imu_ready_chime_pending_ && audio_mode_ == AudioMode::Idle)
        {
            imu_ready_chime_pending_ = false;
            if (rank == 0U && buzzer_enabled_)
            {
                audio_mode_ = AudioMode::ImuReadyChime;
                audio_elapsed_ms_ = 0U;
                freq_hz = evaluateAudioFreqHz(0U);
            }
        }
    }

    const float volume = (freq_hz > 0.0f && std::isfinite(config_.buzzer_volume_duty))
        ? std::clamp(config_.buzzer_volume_duty, 0.0f, 0.5f)
        : 0.0f;

    return SafetyMonitorOutput{
        .state = state,
        .led = computeLed(state, uptime_ms),
        .buzzer_freq_hz = (volume > 0.0f) ? freq_hz : 0.0f,
        .buzzer_volume_duty = volume,
        .allow_watchdog_feed = in_grace || tasks_alive,
        .tasks_alive = tasks_alive,
        .buzzer_enabled = buzzer_enabled_
    };
}
