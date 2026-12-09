#include "chassis_control_task.hpp"

#include <cmath>

#include "cmsis_os.h"
#include "main.h"

#include "User/App/board.hpp"
#include "User/Module/chassis.hpp"
#include "User/RTOS/imu_task.hpp"
#ifdef CHASSIS_MOTION_TRACE
#include "User/Debug/chassis_motion_trace.hpp"
#endif
#include "User/Platform/time.hpp"
#include "User/RTOS/comm_service_task.hpp"

namespace
{
BspCan& busOf(chassis_config::modules::CanBus bus)
{
    return bus == chassis_config::modules::CanBus::Can1 ? board::can1() : board::can2();
}

Chassis chassis{
    busOf(chassis_config::modules::STEERING_BUS),
    busOf(chassis_config::modules::DRIVE_BUS),
    chassis_config::modules::MODULES
};

// 消费 VOFA 功率调试指令，运行期实时生效：
// power.en > 0.5 开启限功，<= 0.5 关闭；power.lim > 0 设定模拟上限（W），<= 0 恢复默认上限。
void updatePowerInputFromVofa(power_limiter::PowerInput& power_input)
{
    float value = 0.0f;
    if (board::vofa().takeCommand("power.en", value) && std::isfinite(value))
    {
        power_input.enabled = (value > 0.5f);
    }
    if (board::vofa().takeCommand("power.lim", value) && std::isfinite(value))
    {
        power_input.power_limit_w = (value > 0.0f) ? value : 0.0f;
    }
}
}
static volatile uint32_t chassis_no_delay_count = 0;

extern "C" void Chassis_Control_Task(void* argument)
{
    (void)argument;
    // 初始化时明确绑定各电机的接收 mailbox。
    if (!chassis.init())
    {
        Error_Handler();
        return;
    }

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(chassis_config::timing::CONTROL_PERIOD_MS);
    static_assert(PERIOD_TICKS > 0);
    uint32_t wake_tick = osKernelGetTickCount();

    ChassisCommand command{};
    bool command_fresh = false;
    power_limiter::PowerInput power_input{};
    power_input.enabled = chassis_config::power::ENABLED_BY_DEFAULT;

    for (;;)
    {
        // 接收底盘请求，保留来源的原始接收时间。
        if (takeChassisCommand(command))
        {
            command_fresh = true;
        }

        // 没有读到请求时，也继续执行控制周期。
        chassis.updateFeedback();

        // 在读取反馈之后取时，避免新反馈的时间戳晚于检查时刻。
        const HeadingSample heading = readImuHeading();
        const uint32_t now_ms = platform::nowMs();
        const uint32_t now_tick = platform::highResTick();

        if (now_ms - command.received_at_ms >= chassis_config::timing::COMMAND_TIMEOUT_MS)
        {
            command_fresh = false;
        }

        updatePowerInputFromVofa(power_input);

        const auto currents = chassis.runControlCycle(
            command, command_fresh, now_ms, now_tick, heading, power_input);
        const auto output = chassis.sendOutput(currents);

        chassis.updateStatus(command, command_fresh, now_ms, output);
#ifdef CHASSIS_MOTION_TRACE
        publishChassisMotion(chassis.status(), heading, chassis.measuredVelocity(now_ms), now_ms);
#endif

        wake_tick += PERIOD_TICKS;

        if (osDelayUntil(wake_tick) != osOK)
        {
            chassis_no_delay_count = chassis_no_delay_count + 1U;
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
