#include "User/RTOS/comm_service_task.hpp"

#include "FreeRTOS.h"
#include "queue.h"
#include "cmsis_os.h"

#include "User/BSP/bsp_uart.hpp"
#include "User/Device/DR16.hpp"
#include "User/Config/chassis_build.hpp"
#include "User/Config/chassis_config.hpp"
#if CHASSIS_ANGLE_TUNING
#include "User/Debug/clock_input.hpp"
#endif

#include <atomic>

namespace
{
StaticQueue_t chassis_queue_control{};
uint8_t chassis_queue_storage[sizeof(ChassisCommand)]{};
std::atomic<QueueHandle_t> chassis_mailbox{nullptr};

StaticQueue_t gimbal_queue_control{};
uint8_t gimbal_queue_storage[sizeof(GimbalCommand)]{};
std::atomic<QueueHandle_t> gimbal_mailbox{nullptr};

StaticQueue_t shooter_queue_control{};
uint8_t shooter_queue_storage[sizeof(ShooterCommand)]{};
std::atomic<QueueHandle_t> shooter_mailbox{nullptr};
}

bool takeChassisCommand(ChassisCommand& command)
{
    const auto queue = chassis_mailbox.load(std::memory_order_acquire);
    return queue != nullptr && xQueueReceive(queue, &command, 0) == pdPASS;
}

bool peekGimbalCommand(GimbalCommand& command)
{
    const auto queue = gimbal_mailbox.load(std::memory_order_acquire);
    return queue != nullptr && xQueuePeek(queue, &command, 0) == pdPASS;
}

bool peekShooterCommand(ShooterCommand& command)
{
    const auto queue = shooter_mailbox.load(std::memory_order_acquire);
    return queue != nullptr && xQueuePeek(queue, &command, 0) == pdPASS;
}

extern "C" void Comm_Service_Task(void* argument)
{
    (void)argument;

    const auto chassis_queue = xQueueCreateStatic(
        1, sizeof(ChassisCommand),
        chassis_queue_storage, &chassis_queue_control);

    const auto gimbal_queue = xQueueCreateStatic(
        1, sizeof(GimbalCommand),
        gimbal_queue_storage, &gimbal_queue_control);

    const auto shooter_queue = xQueueCreateStatic(
        1, sizeof(ShooterCommand),
        shooter_queue_storage, &shooter_queue_control);

    configASSERT(chassis_queue != nullptr);
    configASSERT(gimbal_queue != nullptr);
    configASSERT(shooter_queue != nullptr);

    ChassisCommand chassis_command{};
    GimbalCommand gimbal_command{};
    ShooterCommand shooter_command{};

    // 底盘邮箱从空开始，收到有效遥控帧后再发布。
    xQueueOverwrite(gimbal_queue, &gimbal_command);
    xQueueOverwrite(shooter_queue, &shooter_command);

    chassis_mailbox.store(chassis_queue, std::memory_order_release);
    gimbal_mailbox.store(gimbal_queue, std::memory_order_release);
    shooter_mailbox.store(shooter_queue, std::memory_order_release);

    const bool rx_started = uart3().startReceive();
    configASSERT(rx_started);

    constexpr uint32_t period_ticks = pdMS_TO_TICKS(5);
    static_assert(period_ticks > 0);

    BspUart::RxData data{};
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        bool received_chassis_command = false;
        // 非阻塞读取；限制每周期的处理量，避免持续收包占满任务。
        for (uint16_t i = 0; i < BspUart::QUEUE_LENGTH; ++i)
        {
            if (!uart3().receive(data, 0))
            {
                break;
            }

            if (!dr16.parse(data.data, data.length))
            {
                continue;
            }

            // 每个有效帧覆盖旧命令；坏帧不刷新时间戳。
            chassis_command = {};
            chassis_command.received_at_ms = data.received_at_ms;

            const auto& rc = dr16.getNormalizedRC();

            if (rc.s2 == DR16Receiver::SW_MID)
            {
#if CHASSIS_SPEED_TUNING
                chassis_command.debug_speed_stick = rc.right_y;
#elif CHASSIS_ANGLE_TUNING
                chassis_command.debug_clock_deg =
                    clock_input::clockHeadingDeg(rc.left_x, rc.left_y);
#endif
                chassis_command.enabled = true;
                chassis_command.mode = ChassisMode::Independent;

                chassis_command.velocity = {
                    chassis_config::remote::MAX_LINEAR_MPS * rc.left_y,
                    -chassis_config::remote::MAX_LINEAR_MPS * rc.left_x,
                    -chassis_config::remote::MAX_YAW_RAD_S * rc.right_x
                };
            }

            received_chassis_command = true;

            // 上档：上位机尚未接入，保持失能。
            // 下档：保持失能。
        }

        if (received_chassis_command)
        {
            xQueueOverwrite(chassis_queue, &chassis_command);
        }

        // 云台和发射的映射尚未实现，每周期明确输出失能。
        gimbal_command = {};
        gimbal_command.received_at_ms =
            chassis_command.received_at_ms;

        shooter_command = {};
        shooter_command.received_at_ms =
            chassis_command.received_at_ms;

        xQueueOverwrite(gimbal_queue, &gimbal_command);
        xQueueOverwrite(shooter_queue, &shooter_command);

        wake_tick += period_ticks;

        if (osDelayUntil(wake_tick) != osOK)
        {
            // 已错过截止时刻：重新建立周期，避免连续补发。
            osDelay(period_ticks);
            wake_tick = osKernelGetTickCount();
        }
    }
}
