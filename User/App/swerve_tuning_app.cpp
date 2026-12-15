#include "User/App/app_entry.h"
#include "User/App/board.hpp"

#include <cstdint>
#include <iterator>

#include "cmsis_os.h"
#include "main.h"

#include "User/Config/chassis_config.hpp"
#include "User/Debug/clock_input.hpp"
#include "User/Debug/drive_angle_debug.hpp"
#include "User/Debug/motor_speed_debug.hpp"
#include "User/Debug/steering_angle_debug.hpp"
#include "User/Debug/tuning_input.hpp"
#include "User/Module/SwerveModule.hpp"
#include "User/Module/motor_safety.hpp"
#include "User/Platform/time.hpp"

#define SWERVE_TUNING_DRIVE_SPEED    1
#define SWERVE_TUNING_STEERING_SPEED 2
#define SWERVE_TUNING_DRIVE_ANGLE    3
#define SWERVE_TUNING_STEERING_ANGLE 4

#if !defined(SWERVE_TUNING_MODE)
#error "Select SWERVE_TUNING_MODE in CMake"
#endif

namespace
{
using namespace chassis_config::modules;

BspCan& busOf(CanBus bus)
{
    return bus == CanBus::Can1 ? board::can1() : board::can2();
}

static_assert(chassis_config::tuning::MODULE_INDEX < std::size(MODULES));

SwerveModule wheel{MODULES[chassis_config::tuning::MODULE_INDEX]};
platform::DeltaTimer control_timer{chassis_config::timing::CONTROL_INTERVAL_TIMEOUT_MS};
}

void appSetup()
{
    if (!board::initBasePeripherals())
    {
        Error_Handler();
        return;
    }

    tuning_input::registerCommand();

#if SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_SPEED
    motor_speed_debug::registerCommands(motor_speed_debug::Axis::Drive);
#elif SWERVE_TUNING_MODE == SWERVE_TUNING_STEERING_SPEED
    motor_speed_debug::registerCommands(motor_speed_debug::Axis::Steering);
#elif SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_ANGLE
    drive_angle_debug::registerCommands();
#elif SWERVE_TUNING_MODE == SWERVE_TUNING_STEERING_ANGLE
    steering_angle_debug::registerCommands();
#else
#error "Unhandled SWERVE_TUNING_MODE"
#endif
}

extern "C" void Chassis_Control_Task(void* argument)
{
    (void)argument;

    if (!wheel.bindFeedbackMailboxes(busOf(STEERING_BUS), busOf(DRIVE_BUS)))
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
    MotorThermalGuard thermal_guard;
#if SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_SPEED || \
    SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_ANGLE
    MotorOutputGuard output_guard{MotorOutputGuard::Axes::Drive};
#else
    MotorOutputGuard output_guard{MotorOutputGuard::Axes::Steering};
#endif
    bool stop_confirmed = false;

    for (;;)
    {
        const auto rx = board::pollRemote();

        wheel.updateFeedback();

        const uint32_t now_ms = platform::nowMs();
        const bool remote_online = remote_link.update(
            rx.received_at_ms, rx.interrupted, now_ms, chassis_config::timing::COMMAND_TIMEOUT_MS);

        const auto& rc = board::remote().getNormalizedRC();
#if SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_SPEED || \
    SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_ANGLE
        const bool motor_ready = thermal_guard.updateMotor(
            wheel.isDriveOnline(now_ms), wheel.drive().feedback().temperature);
#else
        const bool motor_ready = thermal_guard.updateMotor(
            wheel.isSteeringOnline(now_ms), wheel.steering().feedback().temperature);
#endif
        // 上电或故障恢复后，先收到健康状态下的新急停档帧，再允许回中档调试。
        if (!remote_online || !motor_ready || output_guard.fault())
            stop_confirmed = false;
        else if (rx.received_at_ms && rc.s2 != DR16Receiver::SW_MID)
            stop_confirmed = true;
        const bool permitted = stop_confirmed && rc.s2 == DR16Receiver::SW_MID;
        const float dt_s = control_timer.step();

#if SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_SPEED
        const auto result = motor_speed_debug::update(
            motor_speed_debug::Axis::Drive, wheel, permitted, rc.right_y, dt_s, now_ms);
        if (!result.active)
        {
            wheel.resetControl();
            control_timer.reset();
        }
#elif SWERVE_TUNING_MODE == SWERVE_TUNING_STEERING_SPEED
        const auto result = motor_speed_debug::update(
            motor_speed_debug::Axis::Steering, wheel, permitted, rc.right_y, dt_s, now_ms);
        if (!result.active)
        {
            wheel.resetControl();
            control_timer.reset();
        }
#elif SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_ANGLE
        const float clock_deg = clock_input::clockHeadingDeg(rc.left_x, rc.left_y);
        const auto result = drive_angle_debug::update(wheel, permitted, clock_deg, dt_s, now_ms);
#elif SWERVE_TUNING_MODE == SWERVE_TUNING_STEERING_ANGLE
        const float clock_deg = clock_input::clockHeadingDeg(rc.left_x, rc.left_y);
        const auto result = steering_angle_debug::update(wheel, permitted, clock_deg, dt_s, now_ms);
#endif

        // 其余未调试轮位和另一轴始终发 0 电流，与整车安全语义一致。
        auto drive_frame = wheel.drive().newFrame();
        auto steering_frame = wheel.steering().newFrame();

#if SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_SPEED || \
    SWERVE_TUNING_MODE == SWERVE_TUNING_DRIVE_ANGLE
        const bool packed = wheel.drive().writeCurrentTo(drive_frame, result.current);
#else
        const bool packed = wheel.steering().writeCurrentTo(steering_frame, result.current);
#endif

        output_guard.submit(busOf(DRIVE_BUS), busOf(STEERING_BUS),
                            drive_frame, steering_frame, now_ms, packed);

        wake_tick += PERIOD_TICKS;
        if (osDelayUntil(wake_tick) != osOK)
        {
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
