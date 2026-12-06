#include "App.h"

#include <cstdint>

#include "cmsis_os.h"
#include "tim.h"

#include "User/BSP/bsp_can.hpp"
#include "User/BSP/bsp_spi.hpp"

#include "User/RTOS/vofa_task.hpp"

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

    initVofaUart();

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
