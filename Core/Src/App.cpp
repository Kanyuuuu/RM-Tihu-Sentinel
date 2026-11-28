#include "App.h"

#include <cstdint>

#include "cmsis_os.h"
#include "tim.h"
#include "usart.h"

#include "User/BSP/bsp_can.hpp"
#include "User/BSP/bsp_spi.hpp"

#include "User/Module/Vofa.hpp"

#include "User/RTOS/imu_task.hpp"

#include "User/Config/chassis_build.hpp"
#if CHASSIS_CONTROL_MODE != CHASSIS_MODE_NORMAL
#include "User/Debug/tuning_input.hpp"
#endif
#if CHASSIS_SPEED_TUNING
#include "User/Debug/motor_speed_debug.hpp"
#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_ANGLE
#include "User/Debug/drive_angle_debug.hpp"
#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_ANGLE
#include "User/Debug/steering_angle_debug.hpp"
#endif

namespace
{
void initDwt()
{
    // 开启 DWT 所需的内核跟踪功能。
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    // 初始化期间先停计数，再清零。
    DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT = 0;

    // 开启 CPU 周期计数。
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    __DSB();
    __ISB();
}
}

void setup()
{
    initDwt();

    // TIM2 是控制和运行统计共用的自由运行计数器。
    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        Error_Handler();
        return;
    }

    const auto can_start = BspCan::startBuses();
    if (can_start != BspCan::StartResult::Ok)
    {
        Error_Handler();
        return;
    }

    // 绑定：VOFA 使用 USART6 发送。
    const bool linked = vofa.link(uart6());
    configASSERT(linked);

    // 订阅：USART6 发送完成后通知 VOFA。
    const bool subscribed = uart6().subscribe(
        BspUart::TxComplete,
        &Vofa<Channelnum>::uartEvent,
        &vofa
    );
    configASSERT(subscribed);

    // 注册通道回传测试命令。
    const auto test_command = vofa.registerCommand("test.value");
    configASSERT(test_command != Vofa<Channelnum>::INVALID_COMMAND);

#if CHASSIS_CONTROL_MODE != CHASSIS_MODE_NORMAL
    tuning_input::registerCommand();
#endif
#if CHASSIS_SPEED_TUNING
    motor_speed_debug::registerCommands();
#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_DRIVE_ANGLE
    drive_angle_debug::registerCommands();
#elif CHASSIS_CONTROL_MODE == CHASSIS_MODE_STEERING_ANGLE
    steering_angle_debug::registerCommands();
#endif

    HAL_TIM_Base_Start(&htim10);
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
}

extern "C" void Safety_Monitor_Task(void *argument)
{
    uint32_t wake_tick = osKernelGetTickCount();

    for(;;)
    {
        wake_tick += pdMS_TO_TICKS(10);
        osDelayUntil(wake_tick);
    }
}

extern "C" void StartVofaTask(void* argument)
{
    (void)argument;

    // 显式启动 USART6 的调试命令接收。
    const bool rx_started = uart6().startReceive();
    configASSERT(rx_started);

    BspUart::RxData data{};
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        // 非阻塞读取，每轮最多处理一个队列容量的数据块。
        for (uint16_t i = 0; i < BspUart::QUEUE_LENGTH; ++i)
        {
            if (!uart6().receive(data, 0))
            {
                break;
            }

            // 组帧和命令解析由 VOFA 模块完成。
            vofa.feed(data.data, data.length);
        }
        // 收到新值时，更新测试通道。
        float value;

        if (vofa.takeCommand("test.value", value))
        {
            vofa.set(0, value);
        }

        // 尝试发送最新显示数据。
        vofa.try_send();

        wake_tick += pdMS_TO_TICKS(5);
        osDelayUntil(wake_tick);
    }
}

