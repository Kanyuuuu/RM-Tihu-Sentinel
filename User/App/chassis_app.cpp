#include "User/App/app_entry.h"
#include "User/App/board.hpp"

#include <cstdint>

#include "cmsis_os.h"
#include "main.h"

void appSetup()
{
    if (!board::initBasePeripherals())
    {
        Error_Handler();
        return;
    }

    // 注册正式底盘运行时 VOFA 调试命令（调度器启动前注册，无并发竞争）。
    const char* const vofa_commands[] = {"power.en", "power.lim", "odom.rst"};
    for (const char* name : vofa_commands)
    {
        const auto id = board::vofa().registerCommand(name);
        configASSERT(id != Vofa::INVALID_COMMAND);
    }

    board::startImuHeater();
}

extern "C" void Safety_Monitor_Task(void* argument)
{
    (void)argument;
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        wake_tick += pdMS_TO_TICKS(10);
        osDelayUntil(wake_tick);
    }
}
