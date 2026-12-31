#include "User/RTOS/comm_service_task.hpp"

#include <atomic>

#include "cmsis_os.h"

#include "User/App/board.hpp"
#include "User/Config/chassis_config.hpp"
#include "User/Module/button_detector.hpp"
#include "User/Module/chassis_remote.hpp"
#include "User/Platform/sync.hpp"
#include "User/Platform/time.hpp"
#include "User/RTOS/safety_monitor_task.hpp"

namespace
{
platform::LatestValue<ArbiterResult> chassis_mailbox;
platform::LatestValue<ChassisCommand> auto_chassis_mailbox;
platform::LatestValue<GimbalYawSample> gimbal_yaw_mailbox;
platform::LatestValue<protocol::HostPowerSample> host_power_mailbox;
platform::LatestValue<CommandSource> active_source_mailbox;
platform::LatestValue<GimbalCommand> gimbal_mailbox;
platform::LatestValue<ShooterCommand> shooter_mailbox;
platform::LatestValue<TaskHeartbeat> comm_heartbeat_mailbox;
platform::LatestValue<TaskHeartbeat> remote_rx_mailbox;

static_assert(std::atomic<bool>::is_always_lock_free);
std::atomic<bool> auto_without_remote_allowed{
    chassis_config::arbiter::ALLOW_AUTO_WITHOUT_REMOTE
};
}

void publishAutoChassisCommand(const ChassisCommand& command)
{
    auto_chassis_mailbox.publish(command);
}

void publishGimbalYaw(const GimbalYawSample& sample)
{
    gimbal_yaw_mailbox.publish(sample);
}

void publishHostPowerInput(const protocol::HostPowerSample& sample)
{
    host_power_mailbox.publish(sample);
}

void setAutoWithoutRemoteAllowed(bool allowed)
{
    auto_without_remote_allowed.store(allowed, std::memory_order_release);
}

bool takeChassisCommand(ArbiterResult& result)
{
    return chassis_mailbox.take(result);
}

GimbalYawSample readGimbalYaw()
{
    GimbalYawSample sample{};
    (void)gimbal_yaw_mailbox.peek(sample);
    return sample;
}

protocol::HostPowerSample readHostPowerInput()
{
    protocol::HostPowerSample sample{};
    (void)host_power_mailbox.peek(sample);
    return sample;
}

CommandSource readActiveCommandSource()
{
    CommandSource source = CommandSource::None;
    (void)active_source_mailbox.peek(source);
    return source;
}

bool peekGimbalCommand(GimbalCommand& command)
{
    return gimbal_mailbox.peek(command);
}

bool peekShooterCommand(ShooterCommand& command)
{
    return shooter_mailbox.peek(command);
}

TaskHeartbeat readCommHeartbeat()
{
    TaskHeartbeat hb{};
    (void)comm_heartbeat_mailbox.peek(hb);
    return hb;
}

bool isRemoteOnline(uint32_t now_ms)
{
    TaskHeartbeat last_rx{};
    if (!remote_rx_mailbox.peek(last_rx) || !last_rx.seen)
    {
        return false;
    }
    return (now_ms - last_rx.last_ms) < chassis_config::timing::COMMAND_TIMEOUT_MS;
}

extern "C" void Comm_Service_Task(void* argument)
{
    (void)argument;

    ChassisCommand remote_cmd{};
    bool remote_seen = false;
    bool remote_estop = true;
    bool remote_interrupted = false;

    ChassisCommand auto_cmd{};
    bool auto_seen = false;

    GimbalCommand gimbal_command{};
    ShooterCommand shooter_command{};

    gimbal_mailbox.publish(gimbal_command);
    shooter_mailbox.publish(shooter_command);
    active_source_mailbox.publish(CommandSource::None);

    const bool rx_started = board::remoteUart().startReceive();
    configASSERT(rx_started);

    constexpr uint32_t period_ticks = pdMS_TO_TICKS(5);
    static_assert(period_ticks > 0);

    ButtonDetector user_key{
        chassis_config::safety::KEY_DEBOUNCE_MS,
        chassis_config::safety::KEY_LONG_PRESS_MS
    };
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        // 1. 先排空串口遥控队列与上位机自动命令槽位，随后再取时，避免新帧时间戳晚于 now_ms。
        const auto rx = board::pollRemote();
        if (rx.interrupted)
        {
            // 仅在曾收到有效遥控帧的情况下锁存断流，避免未插遥控时的悬空引脚毛刺永久锁死无遥控自动模式。
            if (remote_seen)
            {
                remote_interrupted = true;
            }
            remote_cmd = {};
            remote_seen = false;
            remote_estop = true;
            remote_rx_mailbox.publish(TaskHeartbeat{});
        }
        else if (rx.received_at_ms)
        {
            const auto& rc = board::remote().getNormalizedRC();
            remote_interrupted = false;
            remote_seen = true;
            remote_estop = (rc.s2 != DR16Receiver::SW_MID);
            remote_cmd = chassis_remote::makeCommand(rc, *rx.received_at_ms);
            remote_rx_mailbox.publish(TaskHeartbeat{
                .last_ms = *rx.received_at_ms,
                .seen = true
            });
        }

        if (auto_chassis_mailbox.take(auto_cmd))
        {
            auto_seen = true;
        }

        const uint32_t now_ms = platform::nowMs();

        // 2. 周期采样板载 KEY 按键并产生语义事件，通过消息队列投递给安全监控任务消费。
        const ButtonEvent key_event = user_key.update(board::isUserKeyPressed(), now_ms);
        if (key_event == ButtonEvent::ShortPress)
        {
            (void)postSafetyCommand(SafetyCommand{
                .type = SafetyCommandType::SilenceCurrent,
                .flag = false
            });
        }
        else if (key_event == ButtonEvent::LongPress)
        {
            (void)postSafetyCommand(SafetyCommand{
                .type = SafetyCommandType::ToggleBuzzerMute,
                .flag = false
            });
        }

        // 3. 统一多源命令仲裁（遥控急停一票否决 > 遥控手操 > 显式授权自动导航 > NoForce）。
        const bool remote_fresh =
            remote_seen &&
            ((now_ms - remote_cmd.received_at_ms) < chassis_config::timing::COMMAND_TIMEOUT_MS);
        const bool auto_fresh =
            auto_seen &&
            ((now_ms - auto_cmd.received_at_ms) < chassis_config::arbiter::AUTO_CMD_TIMEOUT_MS);

        const ArbiterResult arbitrated = arbitrateChassisCommand(ArbiterInput{
            .remote_cmd = remote_cmd,
            .remote_fresh = remote_fresh,
            .remote_estop = remote_estop,
            .remote_handover_auto = false,
            .auto_cmd = auto_cmd,
            .auto_fresh = auto_fresh,
            .allow_auto_without_remote =
                auto_without_remote_allowed.load(std::memory_order_acquire) &&
                !remote_interrupted
        });

        chassis_mailbox.publish(arbitrated);
        active_source_mailbox.publish(arbitrated.active_source);

        // 云台和发射的映射尚未实现，每周期明确输出失能。
        gimbal_command = {};
        gimbal_command.received_at_ms = remote_cmd.received_at_ms;

        shooter_command = {};
        shooter_command.received_at_ms = remote_cmd.received_at_ms;

        gimbal_mailbox.publish(gimbal_command);
        shooter_mailbox.publish(shooter_command);

        comm_heartbeat_mailbox.publish(TaskHeartbeat{
            .last_ms = now_ms,
            .seen = true
        });

        wake_tick += period_ticks;

        if (osDelayUntil(wake_tick) != osOK)
        {
            // 已错过截止时刻：重新建立周期，避免连续补发。
            osDelay(period_ticks);
            wake_tick = osKernelGetTickCount();
        }
    }
}
