#include "User/RTOS/safety_monitor_task.hpp"

#include <cmath>
#include <cstdint>

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "queue.h"

#include "User/App/board.hpp"
#include "User/Config/chassis_config.hpp"
#include "User/Platform/crash_handler.hpp"
#include "User/Platform/sync.hpp"
#include "User/Platform/time.hpp"
#include "User/RTOS/chassis_control_task.hpp"
#include "User/RTOS/comm_service_task.hpp"
#include "User/RTOS/imu_task.hpp"

namespace
{
constexpr UBaseType_t SAFETY_CMD_QUEUE_LENGTH = 8U;

StaticQueue_t safety_cmd_queue_cb{};
uint8_t safety_cmd_queue_storage[SAFETY_CMD_QUEUE_LENGTH * sizeof(SafetyCommand)]{};
QueueHandle_t safety_cmd_queue = nullptr;

SafetyMonitor safety_monitor{chassis_config::safety::MONITOR_CONFIG};
platform::LatestValue<SafetyMonitorOutput> safety_output_mailbox;

void consumeVofaSafetyCommands()
{
    float beep_en = 0.0f;
    if (board::vofa().takeCommand("beep.en", beep_en) && std::isfinite(beep_en))
    {
        (void)postSafetyCommand(SafetyCommand{
            .type = SafetyCommandType::SetBuzzerEnabled,
            .flag = (beep_en > 0.5f)
        });
    }
}

void drainSafetyCommandQueue()
{
    if (safety_cmd_queue == nullptr)
    {
        return;
    }

    SafetyCommand cmd{};
    while (xQueueReceive(safety_cmd_queue, &cmd, 0) == pdTRUE)
    {
        safety_monitor.applyCommand(cmd);
    }
}
}  // namespace

bool initSafetyCommandQueue()
{
    if (safety_cmd_queue != nullptr)
    {
        return true;
    }

    safety_cmd_queue = xQueueCreateStatic(
        SAFETY_CMD_QUEUE_LENGTH,
        sizeof(SafetyCommand),
        safety_cmd_queue_storage,
        &safety_cmd_queue_cb
    );
    return safety_cmd_queue != nullptr;
}

bool postSafetyCommand(const SafetyCommand& cmd)
{
    if (safety_cmd_queue == nullptr)
    {
        return false;
    }
    return xQueueSend(safety_cmd_queue, &cmd, 0) == pdTRUE;
}

bool peekSafetyMonitorOutput(SafetyMonitorOutput& out)
{
    return safety_output_mailbox.peek(out);
}

extern "C" void Safety_Monitor_Task(void* argument)
{
    (void)argument;

    constexpr uint32_t PERIOD_TICKS = pdMS_TO_TICKS(chassis_config::safety::MONITOR_PERIOD_MS);
    constexpr uint32_t DIAG_PERIOD_MS = 500U;
    static_assert(PERIOD_TICKS > 0);
    uint32_t wake_tick = osKernelGetTickCount();
    uint32_t last_tx_fault_count = 0;
    uint32_t last_diag_ms = 0U;
    bool diag_primed = false;

    for (;;)
    {
        // 1. 汇集 VOFA 安全指令到统一命令队列，再由消费端统一排空执行。
        consumeVofaSafetyCommands();
        drainSafetyCommandQueue();

        // 2. 在任务上下文周期巡检并尝试自愈 CAN1 / CAN2 Bus-Off。
        (void)board::can1().recoverIfBusOff();
        (void)board::can2().recoverIfBusOff();

        // 3. 采集三路核心任务心跳与全车健康快照。
        const uint32_t now_ms = platform::nowMs();
        ChassisStatus chassis_status{};
        const bool has_chassis_status = peekChassisStatus(chassis_status);

        SystemHealthSnapshot snapshot{};
        snapshot.chassis_hb = readChassisHeartbeat();
        snapshot.imu_hb = readImuHeartbeat();
        snapshot.comm_hb = readCommHeartbeat();
        snapshot.chassis_status_valid = has_chassis_status && chassis_status.updated;
        snapshot.all_motors_online = has_chassis_status && chassis_status.all_motors_online;
        snapshot.motor_over_temp = has_chassis_status && chassis_status.over_temperature;
        snapshot.chassis_active =
            has_chassis_status && (chassis_status.mode != ChassisMode::NoForce);
        snapshot.can_bus_off = board::can1().isBusOff() || board::can2().isBusOff();
        // 短故障可能在两次 20 ms 巡检之间恢复，用累计次数保留触发事件。
        if (has_chassis_status)
        {
            snapshot.can_tx_fault = chassis_status.tx_fault ||
                                    chassis_status.tx_fault_count != last_tx_fault_count;
            last_tx_fault_count = chassis_status.tx_fault_count;
        }
        snapshot.imu_health = readImuHealth();
        snapshot.remote_online = isRemoteOnline(now_ms);
        snapshot.auto_handover_latched = isAutoHandoverLatched();
        snapshot.auto_nav_active = (readActiveCommandSource() == CommandSource::AutoNav);
        snapshot.auto_nav_rx_error = isAutoNavRxErrorActive();

        // 4. 推进纯逻辑安全监控与声光节拍器，驱动外设并按心跳核验决定是否喂狗。
        const SafetyMonitorOutput out = safety_monitor.update(snapshot, now_ms);
        safety_output_mailbox.publish(out);

        board::setRgbLed(out.led.r, out.led.g, out.led.b);
        board::setBuzzer(out.buzzer_freq_hz, out.buzzer_volume_duty);
        if (out.allow_watchdog_feed)
        {
            board::feedWatchdog();
        }

        if (!diag_primed || (now_ms - last_diag_ms) >= DIAG_PERIOD_MS)
        {
            crashHandlerUpdateRuntimeDiagnostics(now_ms, readChassisNoDelayCount());
            last_diag_ms = now_ms;
            diag_primed = true;
        }

        wake_tick += PERIOD_TICKS;
        if (osDelayUntil(wake_tick) != osOK)
        {
            osDelay(PERIOD_TICKS);
            wake_tick = osKernelGetTickCount();
        }
    }
}
