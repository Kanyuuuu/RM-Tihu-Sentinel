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
#include "User/Module/SwerveModule.hpp"
#include "User/Platform/time.hpp"

namespace
{
using namespace chassis_config::modules;

enum class StepMode : uint8_t
{
    Disabled = 0,  // s2 下档 / 遥控断联 / 任意电机离线：全车失能发 0 电流，允许改参
    HoldZero = 1,  // s2 中档：4 舵锁 0°，4 驱闭环 0 RPM（对齐预备 + 主动刹车反向阶跃）
    StepRun  = 2,  // s2 上档：4 舵锁 0°，4 驱同步纯阶跃（绕过斜坡）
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

// 每拍均消费 VOFA 指令；仅在 Disabled（下档全失能）时应用，避免中/上档误发指令滞后生效。
void consumeVofaCommands(bool allow_apply)
{
    const auto& current_pid = wheels[0].driveSpeedPid();
    float kp = current_pid.kp;
    float ki = current_pid.ki;
    float kd = current_pid.kd;
    bool gains_changed = false;

    auto read_gain = [&](const char* name, float& gain)
    {
        float value = 0.0f;
        if (board::vofa().takeCommand(name, value) &&
            allow_apply && std::isfinite(value) && value >= 0.0f && value != gain)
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
    if (board::vofa().takeCommand("step.rpm", rpm) && allow_apply && std::isfinite(rpm))
    {
        step_target_rpm = std::clamp(rpm, -MAX_STEP_RPM, MAX_STEP_RPM);
    }
}

bool allWheelsOnline(uint32_t now_ms)
{
    for (const auto& wheel : wheels)
    {
        if (!wheel.isOnline(now_ms))
        {
            return false;
        }
    }
    return true;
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
        ready ? 1.0f : 0.0f                   // CH11 就绪标志（8 电机在线且 4 舵对齐）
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

    const char* const names[] = {"drive.kp", "drive.ki", "drive.kd", "step.rpm"};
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

    std::optional<uint32_t> last_rc_rx_ms;
    BspUart::RxData uart_rx{};
    bool step_armed = false;

    for (;;)
    {
        for (uint16_t i = 0; i < BspUart::QUEUE_LENGTH && board::remoteUart().receive(uart_rx, 0); ++i)
        {
            if (board::remote().parse(uart_rx.data, uart_rx.length))
            {
                last_rc_rx_ms = uart_rx.received_at_ms;
            }
        }

        for (auto& wheel : wheels)
        {
            wheel.updateFeedback();
        }

        const uint32_t now_ms = platform::nowMs();
        if (last_rc_rx_ms &&
            now_ms - *last_rc_rx_ms >= chassis_config::timing::COMMAND_TIMEOUT_MS)
        {
            last_rc_rx_ms.reset();
        }

        const bool remote_online = last_rc_rx_ms.has_value();
        const bool online = allWheelsOnline(now_ms);
        const bool aligned_enter = online && allSteeringAligned(ALIGN_ENTER_RAD);
        const bool aligned_hold = online && allSteeringAligned(ALIGN_ABORT_RAD);

        const auto& rc = board::remote().getNormalizedRC();
        StepMode mode = StepMode::Disabled;
        if (remote_online && online)
        {
            if (rc.s2 == DR16Receiver::SW_MID)
            {
                mode = StepMode::HoldZero;
            }
            else if (rc.s2 == DR16Receiver::SW_UP)
            {
                mode = StepMode::StepRun;
            }
        }

        // 仅在下档全失能（Disabled）时应用 VOFA 参数；其余状态消费并丢弃。
        consumeVofaCommands(mode == StepMode::Disabled);

        auto drive_frame = wheels[0].drive().newFrame();
        auto steering_frame = wheels[0].steering().newFrame();
        std::array<int16_t, 4> drive_currents{};
        float active_rpm = 0.0f;

        if (mode == StepMode::Disabled)
        {
            step_armed = false;
            control_timer.reset();
            for (auto& wheel : wheels)
            {
                wheel.resetControl();
            }
        }
        else
        {
            const float dt_s = control_timer.step();
            if (mode == StepMode::StepRun)
            {
                if (!step_armed)
                {
                    step_armed = aligned_enter;
                }
                else if (!aligned_hold)
                {
                    step_armed = false;
                }
            }
            else
            {
                step_armed = false;
            }

            active_rpm = (mode == StepMode::StepRun && step_armed) ? step_target_rpm : 0.0f;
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
                (void)wheels[i].steering().writeCurrentTo(steering_frame, steer_cur);
                (void)wheels[i].drive().writeCurrentTo(drive_frame, drive_cur);
            }
        }

        (void)drive_bus.sendFrame(drive_frame);
        (void)steering_bus.sendFrame(steering_frame);

        publishTelemetry(active_rpm, drive_currents, mode, aligned_enter);

        wake_tick += PERIOD_TICKS;
        if (osDelayUntil(wake_tick) != osOK)
        {
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
