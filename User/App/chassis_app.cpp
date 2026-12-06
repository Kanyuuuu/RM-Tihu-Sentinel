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
