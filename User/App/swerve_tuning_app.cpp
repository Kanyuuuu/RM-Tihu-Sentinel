#include "User/App/app_entry.h"

#include <cstdint>
#include <iterator>
#include <optional>

#include "cmsis_os.h"
#include "main.h"
#include "tim.h"

#include "User/BSP/bsp_can.hpp"
#include "User/BSP/bsp_uart.hpp"
#include "User/Config/chassis_config.hpp"
#include "User/Debug/clock_input.hpp"
#include "User/Debug/drive_angle_debug.hpp"
#include "User/Debug/motor_speed_debug.hpp"
#include "User/Debug/steering_angle_debug.hpp"
#include "User/Debug/tuning_input.hpp"
#include "User/Device/DR16.hpp"
#include "User/Module/SwerveModule.hpp"
#include "User/Platform/time.hpp"
#include "User/RTOS/vofa_task.hpp"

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
    return bus == CanBus::Can1 ? can1() : can2();
}

static_assert(chassis_config::tuning::MODULE_INDEX < std::size(MODULES));

SwerveModule wheel{MODULES[chassis_config::tuning::MODULE_INDEX]};
platform::DeltaTimer control_timer{chassis_config::timing::CONTROL_INTERVAL_TIMEOUT_MS};
}

void appSetup()
{
    if (HAL_TIM_Base_Start(&htim2) != HAL_OK ||
        BspCan::startBuses() != BspCan::StartResult::Ok)
    {
        Error_Handler();
        return;
    }

    initVofaUart();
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

    const bool rx_started = uart3().startReceive();
    configASSERT(rx_started);

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(chassis_config::timing::CONTROL_PERIOD_MS);
    static_assert(PERIOD_TICKS > 0);
    uint32_t wake_tick = osKernelGetTickCount();

    std::optional<uint32_t> last_rc_rx_ms;
    BspUart::RxData uart_rx{};

    for (;;)
    {
        for (uint16_t i = 0; i < BspUart::QUEUE_LENGTH && uart3().receive(uart_rx, 0); ++i)
        {
            if (dr16.parse(uart_rx.data, uart_rx.length))
            {
                last_rc_rx_ms = uart_rx.received_at_ms;
            }
        }

        wheel.updateFeedback();

        const uint32_t now_ms = platform::nowMs();
        if (last_rc_rx_ms &&
            now_ms - *last_rc_rx_ms >= chassis_config::timing::COMMAND_TIMEOUT_MS)
        {
            last_rc_rx_ms.reset();
        }

        const auto& rc = dr16.getNormalizedRC();
        const bool permitted = last_rc_rx_ms.has_value() && rc.s2 == DR16Receiver::SW_MID;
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
        (void)wheel.drive().writeCurrentTo(drive_frame, result.current);
#else
        (void)wheel.steering().writeCurrentTo(steering_frame, result.current);
#endif

        (void)busOf(DRIVE_BUS).sendFrame(drive_frame);
        (void)busOf(STEERING_BUS).sendFrame(steering_frame);

        wake_tick += PERIOD_TICKS;
        if (osDelayUntil(wake_tick) != osOK)
        {
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
