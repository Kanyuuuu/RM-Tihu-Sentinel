#pragma once

#include <cstdint>
#include <type_traits>

enum class ImuHealth : uint8_t
{
    Calibrating = 0,
    Ready,
    InitFailed,
    Fault
};

enum class SystemState : uint8_t
{
    OverTemp = 0,     // 优先级 1：电机过温保护（红灯快闪）
    MotorOrCanFault,  // 优先级 2：电机离线或 CAN Bus-Off（红灯慢闪）
    ImuFault,         // 优先级 3：IMU 初始化失败或运行故障（紫灯快闪）
    ImuCalibrating,   // 优先级 4：IMU 开机温控/零偏标定中（蓝灯慢闪）
    RemoteOffline,    // 优先级 5：遥控器离线（黄灯慢闪）
    AutoNavInvalid,   // 优先级 6a：已进入自动控制但命令无效/超时或近 300 ms 出现解析/溢出错误（红灯常亮，无报警音）
    AutoNavActive,    // 优先级 6b：上位机自动导航接管运行且无解析错误（青灯常亮）
    Standby,          // 优先级 6c：全部正常，NoForce 待机（绿灯慢闪）
    Active            // 优先级 6d：全部正常，遥控使能运行（绿灯常亮）
};

enum class SafetyCommandType : uint8_t
{
    None = 0,
    SilenceCurrent,    // 停止事件：立即停止当前正在播放的开机音或故障报警
    ToggleBuzzerMute,  // 切换全局蜂鸣器静音开关
    SetBuzzerEnabled   // 显式设置蜂鸣器全局总开关（供 VOFA beep.en=0/1 使用）
};

// 通过 FreeRTOS 静态消息队列传递的安全控制命令（平凡可拷贝）。
struct SafetyCommand
{
    SafetyCommandType type = SafetyCommandType::None;
    bool flag = false;
};

static_assert(
    std::is_trivially_copyable_v<SafetyCommand>,
    "SafetyCommand must be trivially copyable for RTOS message queues"
);

struct TaskHeartbeat
{
    uint32_t last_ms = 0U;
    bool seen = false;
};

// 全车健康快照：由 Safety_Monitor_Task 周期汇聚后喂入纯逻辑 SafetyMonitor。
struct SystemHealthSnapshot
{
    TaskHeartbeat chassis_hb{};
    TaskHeartbeat imu_hb{};
    TaskHeartbeat comm_hb{};

    bool chassis_status_valid = false;
    bool all_motors_online = false;
    bool motor_over_temp = false;
    bool chassis_active = false;

    bool can_bus_off = false;
    bool can_tx_fault = false;
    ImuHealth imu_health = ImuHealth::Calibrating;
    bool remote_online = false;
    bool auto_handover_latched = false;
    bool auto_nav_active = false;
    bool auto_nav_rx_error = false;
};

struct SafetyMonitorConfig
{
    uint32_t startup_grace_ms = 3000U;         // 上电启动宽限期（允许外设初始化完成再核验心跳）
    uint32_t task_heartbeat_timeout_ms = 300U; // 核心任务心跳超时阈值，ms
    uint8_t alarm_burst_limit = 2U;            // 单次故障最多鸣叫轮数，结束后自动停止防吵
    bool buzzer_enabled_by_default = true;     // 开机默认是否启用蜂鸣器
    float buzzer_volume_duty = 0.25f;          // 默认占空比（范围 [0, 0.5]）
};

struct RgbState
{
    bool r = false;
    bool g = false;
    bool b = false;
};

struct SafetyMonitorOutput
{
    SystemState state = SystemState::ImuCalibrating;
    RgbState led{};
    float buzzer_freq_hz = 0.0f;      // <= 0 表示静音
    float buzzer_volume_duty = 0.0f;  // PWM 占空比，[0, 0.5]
    bool allow_watchdog_feed = true;  // 仅当宽限期内或三核心任务心跳全活时为 true
    bool tasks_alive = false;         // 三核心任务当前心跳是否全部新鲜
    bool buzzer_enabled = true;       // 当前全局蜂鸣器使能状态
};

// 纯逻辑全车安全监控与声光节拍器（无 HAL/RTOS 依赖，可在 PC 100% 单元测试）。
class SafetyMonitor
{
public:
    explicit SafetyMonitor(const SafetyMonitorConfig& config = {});

    // 消费来自消息队列的一条安全命令（消音停止事件、静音开关等）。
    void applyCommand(const SafetyCommand& cmd);

    // 按当前健康快照与毫秒时基推进状态评估、RGB 闪烁、非阻塞蜂鸣器播放与喂狗决策。
    SafetyMonitorOutput update(const SystemHealthSnapshot& snapshot, uint32_t now_ms);

    bool isBuzzerEnabled() const { return buzzer_enabled_; }

private:
    enum class AudioMode : uint8_t
    {
        Idle = 0,
        Startup,
        ImuReadyChime,
        FaultAlarm
    };

    static SystemState resolveSystemState(const SystemHealthSnapshot& snapshot);
    static uint8_t faultRank(SystemState state);
    static RgbState computeLed(SystemState state, uint32_t elapsed_ms);
    float evaluateAudioFreqHz(uint32_t dt_ms);

    SafetyMonitorConfig config_{};
    bool buzzer_enabled_ = true;

    bool initialized_ = false;
    uint32_t start_ms_ = 0U;
    uint32_t last_ms_ = 0U;

    AudioMode audio_mode_ = AudioMode::Startup;
    SystemState active_alarm_state_ = SystemState::Standby;
    uint32_t audio_elapsed_ms_ = 0U;

    uint8_t current_fault_rank_ = 0U;
    uint8_t acknowledged_fault_rank_ = 0U;
    bool imu_ever_ready_ = false;
    bool imu_ready_chime_pending_ = false;
};
