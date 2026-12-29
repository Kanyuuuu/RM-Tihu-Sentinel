#include "User/App/app_entry.h"
#include "User/App/board.hpp"
#include "User/RTOS/safety_monitor_task.hpp"

#include "cmsis_os.h"
#include "main.h"

void appSetup()
{
    if (!board::initBasePeripherals())
    {
        Error_Handler();
        return;
    }

    if (!initSafetyCommandQueue())
    {
        Error_Handler();
        return;
    }

    // 注册正式底盘运行时 VOFA 调试命令（调度器启动前注册，无并发竞争）。
    const char* const vofa_commands[] = {
        "power.en", "power.lim", "odom.rst", "beep.en",
        "yaw.hold", "yaw.kp", "yaw.ki", "yaw.kd", "yaw.step",
        "spin.wz", "spin.comp", "spin.var", "spin.ref"
    };
    for (const char* name : vofa_commands)
    {
        const auto id = board::vofa().registerCommand(name);
        configASSERT(id != Vofa::INVALID_COMMAND);
    }

    board::setRgbLed(false, false, false);
    board::startBuzzer();
    board::startImuHeater();
}
