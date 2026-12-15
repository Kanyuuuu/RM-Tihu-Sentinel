#include "User/App/app_entry.h"
#include "User/App/board.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <numbers>
#include <optional>

#include "cmsis_os.h"
#include "main.h"

#include "User/Config/chassis_config.hpp"
#include "User/Debug/tuning_input.hpp"
#include "User/Module/SwerveModule.hpp"
#include "User/Module/motor_safety.hpp"
#include "User/Platform/time.hpp"

namespace
{
using namespace chassis_config::modules;

enum class StepMode : uint8_t
{
    Disabled = 0,  // S2 上下档、断联或故障：全车失能。仅健康且主动下档允许改参。
    HoldZero = 1,  // S2 中档：舵向对齐，驱动闭环 0 RPM。step.run=0 回到此状态。
    StepRun  = 2,  // S2 中档且对齐后收到新的 step.run=1。S1 不参与阶跃控制。
};

constexpr float DEG_TO_RAD = std::numbers::pi_v<float> / 180.0f;
// 进入阶跃前须严格在 ±5° 内；运行中超过 ±15° 立即保护停驱。
constexpr float ALIGN_ENTER_RAD = 5.0f * DEG_TO_RAD;
constexpr float ALIGN_ABORT_RAD = 15.0f * DEG_TO_RAD;
constexpr float MAX_STEP_RPM = chassis_config::tuning::DRIVE_MAX_ROTOR_RPM;

static_assert(MAX_STEP_RPM > 0.0f);

constexpr bool oneCommandGroupPerAxis()
{
    const auto drive_group = M3508{MODULES[0].drive_id}.commandId();
    const auto steering_group = GM6020{MODULES[0].steering_id}.commandId();
    for (const auto& wheel : MODULES)
    {
        if (M3508{wheel.drive_id}.commandId() != drive_group ||
            GM6020{wheel.steering_id}.commandId() != steering_group)
        {
            return false;
        }
    }
    return true;
}

static_assert(oneCommandGroupPerAxis(), "Each axis must fit in a single CAN command frame");

BspCan& busOf(CanBus bus)
{
    return bus == CanBus::Can1 ? board::can1() : board::can2();
}

std::array<SwerveModule, 4> wheels = {
    SwerveModule{MODULES[0]},
    SwerveModule{MODULES[1]},
    SwerveModule{MODULES[2]},
    SwerveModule{MODULES[3]}
};

platform::DeltaTimer control_timer{chassis_config::timing::CONTROL_INTERVAL_TIMEOUT_MS};
float step_target_rpm = 0.0f;

// 仅接受进入当前许可状态后开始接收的命令，防止旧命令排队或跨断联分包后生效。
struct CommandWindow
{
    std::optional<uint32_t> since_ms;

    void update(bool allowed, uint32_t now_ms)
    {
        if (!allowed)
            since_ms.reset();
        else if (!since_ms)
            since_ms = now_ms;
    }

    bool accepts(uint32_t received_ms, uint32_t now_ms) const
    {
        return since_ms && (now_ms - received_ms < now_ms - *since_ms);
    }
};

void consumeVofaCommands(const CommandWindow& config, uint32_t now_ms)
{
    const auto& current_pid = wheels[0].driveSpeedPid();
    float kp = current_pid.kp;
    float ki = current_pid.ki;
    float kd = current_pid.kd;
    bool gains_changed = false;

    auto read_gain = [&](const char* name, float& gain)
    {
        float value = 0.0f;
        uint32_t received_ms = 0;
        if (board::vofa().takeCommand(name, value, &received_ms) &&
            config.accepts(received_ms, now_ms) &&
            std::isfinite(value) && value >= 0.0f && value != gain)
        {
            gain = value;
            gains_changed = true;
        }
    };

    read_gain("drive.kp", kp);
    read_gain("drive.ki", ki);
    read_gain("drive.kd", kd);

    if (gains_changed)
    {
        for (auto& wheel : wheels)
        {
            (void)wheel.setDriveSpeedGains(kp, ki, kd);
        }
    }

    float rpm = 0.0f;
    uint32_t received_ms = 0;
    if (board::vofa().takeCommand("step.rpm", rpm, &received_ms) &&
        config.accepts(received_ms, now_ms) && std::isfinite(rpm))
    {
        step_target_rpm = std::clamp(rpm, -MAX_STEP_RPM, MAX_STEP_RPM);
    }
}

bool allSteeringAligned(float max_error_rad)
{
    for (const auto& wheel : wheels)
    {
        const float angle_rad = wheel.steeringAngleRad();
        if (!std::isfinite(angle_rad) || std::fabs(angle_rad) > max_error_rad)
        {
            return false;
        }
    }
    return true;
}

void publishTelemetry(
    float active_rpm,
    const std::array<int16_t, 4>& drive_currents,
    StepMode mode,
    bool ready)
{
    float measured_rpm[4]{};
    float rpm_sum = 0.0f;
    float current_sum = 0.0f;

    for (std::size_t i = 0; i < wheels.size(); ++i)
    {
        const float dir = static_cast<float>(MODULES[i].drive_direction);
        measured_rpm[i] = static_cast<float>(wheels[i].drive().feedback().speed_rpm) * dir;
        rpm_sum += measured_rpm[i];
        current_sum += static_cast<float>(drive_currents[i]) * dir;
    }

    const auto& pid = wheels[0].driveSpeedPid();
    const float channels[] = {
        active_rpm,                           // CH0 当前实际生效的阶跃目标 RPM
        measured_rpm[0],                      // CH1 左前实测前向 RPM
        measured_rpm[1],                      // CH2 右前实测前向 RPM
        measured_rpm[2],                      // CH3 右后实测前向 RPM
        measured_rpm[3],                      // CH4 左后实测前向 RPM
        rpm_sum * 0.25f,                      // CH5 四轮平均前向 RPM
        pid.kp, pid.ki, pid.kd,               // CH6~8 当前驱动速度环 PID
        current_sum * 0.25f,                  // CH9 四轮平均前向驱动电流 raw
        static_cast<float>(mode),             // CH10 状态码（0 失能 / 1 零速刹车 / 2 正向阶跃）
        ready ? 1.0f : 0.0f                   // CH11 中档、链路与电机正常、4 舵对齐
    };
    static_assert(std::size(channels) == Vofa::CHANNEL_COUNT);
    board::vofa().setChannels(0, channels);
}
}

void appSetup()
{
    if (!board::initBasePeripherals())
    {
        Error_Handler();
        return;
    }

    const char* const names[] = {"drive.kp", "drive.ki", "drive.kd", "step.rpm", "step.run"};
    for (const char* name : names)
    {
        const auto id = board::vofa().registerCommand(name);
        configASSERT(id != Vofa::INVALID_COMMAND);
    }
}

extern "C" void Chassis_Control_Task(void* argument)
{
    (void)argument;

    auto& steering_bus = busOf(STEERING_BUS);
    auto& drive_bus = busOf(DRIVE_BUS);
    for (auto& wheel : wheels)
    {
        if (!wheel.bindFeedbackMailboxes(steering_bus, drive_bus))
        {
            Error_Handler();
            return;
        }
    }

    const bool rx_started = board::remoteUart().startReceive();
    configASSERT(rx_started);

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(chassis_config::timing::CONTROL_PERIOD_MS);
    static_assert(PERIOD_TICKS > 0);
    uint32_t wake_tick = osKernelGetTickCount();

    tuning_input::RemoteLink remote_link;
    MotorThermalGuard thermal_guard;
    MotorOutputGuard output_guard;
    CommandWindow config_window;
    CommandWindow start_window;
    bool stop_confirmed = false;
    bool align_ready = false;
    bool step_armed = false;

    for (;;)
    {
        const auto rx = board::pollRemote();

        for (auto& wheel : wheels)
        {
            wheel.updateFeedback();
        }

        const uint32_t now_ms = platform::nowMs();
        const bool remote_online = remote_link.update(
            rx.received_at_ms, rx.interrupted, now_ms, chassis_config::timing::COMMAND_TIMEOUT_MS);

        const bool motors_ready = thermal_guard.updateWheels(wheels, now_ms);
        const bool vofa_interrupted = board::vofa().takeRxInterruption();
        const bool healthy = remote_online && motors_ready && !output_guard.fault();
        const auto s2 = board::remote().getNormalizedRC().s2;
        // 上电或故障恢复后，先收到健康状态下的新急停档帧，再允许回中档使能（与单轮调参语义一致）。
        if (!healthy)
            stop_confirmed = false;
        else if (rx.received_at_ms && s2 != DR16Receiver::SW_MID)
            stop_confirmed = true;
        const bool enabled = healthy && stop_confirmed && s2 == DR16Receiver::SW_MID;
        const float dt_s = enabled ? control_timer.step() : 0.0f;

        // 离线、失准、过温、错过控制周期或离开中档均撤销对齐就绪与启动授权；
        // 进入 2° 对齐后，只要未超 10° 退出阈值即保持窗口开启，避免落地微抖吞掉 step.run=1。
        if (!enabled || vofa_interrupted || dt_s <= 0.0f || !allSteeringAligned(ALIGN_ABORT_RAD))
        {
            align_ready = false;
            step_armed = false;
        }
        else if (allSteeringAligned(ALIGN_ENTER_RAD))
        {
            align_ready = true;
        }
        const bool ready = align_ready;
        config_window.update(healthy && !vofa_interrupted && s2 == DR16Receiver::SW_DOWN, now_ms);
        start_window.update(ready, now_ms);
        consumeVofaCommands(config_window, now_ms);

        float run = 0.0f;
        uint32_t run_ms = 0;
        if (board::vofa().takeCommand("step.run", run, &run_ms))
        {
            step_armed = run == 1.0f && start_window.accepts(run_ms, now_ms);
        }
        const StepMode mode = !enabled ? StepMode::Disabled :
                              (step_armed ? StepMode::StepRun : StepMode::HoldZero);

        auto drive_frame = wheels[0].drive().newFrame();
        auto steering_frame = wheels[0].steering().newFrame();
        std::array<int16_t, 4> drive_currents{};
        float active_rpm = 0.0f;
        bool packed = true;

        if (mode == StepMode::Disabled)
        {
            control_timer.reset();
            for (auto& wheel : wheels)
            {
                wheel.resetControl();
            }
        }
        else
        {
            active_rpm = step_armed ? step_target_rpm : 0.0f;
            constexpr SwerveWheelTarget straight_target{.speed_mps = 0.0f, .angle_rad = 0.0f};

            for (std::size_t i = 0; i < wheels.size(); ++i)
            {
                const int16_t steer_cur =
                    wheels[i].updateSteeringControl(straight_target, dt_s, now_ms).current;
                const float motor_target_rpm =
                    active_rpm * static_cast<float>(MODULES[i].drive_direction);
                const int16_t drive_cur =
                    wheels[i].updateDriveSpeedControl(motor_target_rpm, dt_s, now_ms);

                drive_currents[i] = drive_cur;
                packed &= wheels[i].steering().writeCurrentTo(steering_frame, steer_cur);
                packed &= wheels[i].drive().writeCurrentTo(drive_frame, drive_cur);
            }
        }

        const auto output = output_guard.submit(
            drive_bus, steering_bus, drive_frame, steering_frame, now_ms, packed);
        if (output_guard.fault())
        {
            step_armed = false;
            align_ready = false;
        }
        if (output.forced_zero)
        {
            publishTelemetry(0.0f, {}, StepMode::Disabled, false);
        }
        else
        {
            publishTelemetry(active_rpm, drive_currents, mode, ready);
        }

        wake_tick += PERIOD_TICKS;
        if (osDelayUntil(wake_tick) != osOK)
        {
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
