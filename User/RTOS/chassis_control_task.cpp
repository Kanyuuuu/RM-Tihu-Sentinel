#include "chassis_control_task.hpp"

#include "cmsis_os.h"
#include "main.h"

#include "User/Module/chassis.hpp"
#include "User/RTOS/comm_service_task.hpp"

static constexpr uint32_t CHASSIS_PERIOD_MS = 2;

static Chassis chassis;
static volatile uint32_t chassis_no_delay_count = 0;

extern "C" void Chassis_Control_Task(void* argument)
{
    (void)argument;
    // 初始化时明确绑定各电机的接收 mailbox。
    chassis.init();

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(CHASSIS_PERIOD_MS);
    static_assert(PERIOD_TICKS > 0);
    uint32_t wake_tick = osKernelGetTickCount();

    ChassisCommand command{};
    bool have_command = false;

    for (;;)
    {
        // 接收底盘请求，保留来源的原始接收时间。
        if (peekChassisCommand(command))
        {
            have_command = true;
        }

        // 没有读到请求时，也继续执行控制周期。
        chassis.updateFeedback();

        // 在读取反馈之后取时，避免新反馈的时间戳晚于检查时刻。
        const uint32_t now_ms = HAL_GetTick();

        const bool command_fresh = have_command &&
            now_ms - command.received_at_ms < CHASSIS_COMMAND_TIMEOUT_MS;

        const auto currents = chassis.runControlCycle(command, command_fresh, now_ms);
        const bool output_submitted = chassis.sendOutput(currents);

        chassis.updateStatus(command, command_fresh, now_ms, output_submitted);

#if CHASSIS_SPEED_TUNING
        chassis.publishDebug(now_ms, currents);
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
