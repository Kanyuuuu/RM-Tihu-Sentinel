#include "User/RTOS/comm_service_task.hpp"

#include "cmsis_os.h"

#include "User/App/board.hpp"
#include "User/Module/chassis_remote.hpp"
#include "User/Platform/sync.hpp"

#include <optional>

namespace
{
platform::LatestValue<ChassisCommand> chassis_mailbox;
platform::LatestValue<GimbalCommand> gimbal_mailbox;
platform::LatestValue<ShooterCommand> shooter_mailbox;
}

bool takeChassisCommand(ChassisCommand& command)
{
    return chassis_mailbox.take(command);
}

bool peekGimbalCommand(GimbalCommand& command)
{
    return gimbal_mailbox.peek(command);
}

bool peekShooterCommand(ShooterCommand& command)
{
    return shooter_mailbox.peek(command);
}

extern "C" void Comm_Service_Task(void* argument)
{
    (void)argument;

    ChassisCommand chassis_command{};
    GimbalCommand gimbal_command{};
    ShooterCommand shooter_command{};

    // 底盘邮箱从空开始，收到有效遥控帧后再发布。
    gimbal_mailbox.publish(gimbal_command);
    shooter_mailbox.publish(shooter_command);

    const bool rx_started = board::remoteUart().startReceive();
    configASSERT(rx_started);

    constexpr uint32_t period_ticks = pdMS_TO_TICKS(5);
    static_assert(period_ticks > 0);

    BspUart::RxData data{};
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        // 每批只发布最后一帧有效输入，并保留串口记录的接收时间。
        std::optional<uint32_t> latest_rx_ms;
        for (uint16_t i = 0; i < BspUart::QUEUE_LENGTH; ++i)
        {
            if (!board::remoteUart().receive(data, 0))
                break;
            if (board::remote().parse(data.data, data.length))
                latest_rx_ms = data.received_at_ms;
        }
        if (latest_rx_ms.has_value())
        {
            chassis_command = chassis_remote::makeCommand(
                board::remote().getNormalizedRC(), latest_rx_ms.value());
            chassis_mailbox.publish(chassis_command);
        }

        // 云台和发射的映射尚未实现，每周期明确输出失能。
        gimbal_command = {};
        gimbal_command.received_at_ms =
            chassis_command.received_at_ms;

        shooter_command = {};
        shooter_command.received_at_ms =
            chassis_command.received_at_ms;

        gimbal_mailbox.publish(gimbal_command);
        shooter_mailbox.publish(shooter_command);

        wake_tick += period_ticks;

        if (osDelayUntil(wake_tick) != osOK)
        {
            // 已错过截止时刻：重新建立周期，避免连续补发。
            osDelay(period_ticks);
            wake_tick = osKernelGetTickCount();
        }
    }
}
