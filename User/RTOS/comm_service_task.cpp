#include "User/RTOS/comm_service_task.hpp"

#include <array>
#include <atomic>
#include <span>

#include "cmsis_os.h"

#include "User/App/board.hpp"
#include "User/Config/chassis_config.hpp"
#include "User/Module/button_detector.hpp"
#include "User/Module/chassis_remote.hpp"
#include "User/Platform/sync.hpp"
#include "User/Platform/time.hpp"
#include "User/Protocol/nav26_protocol.hpp"
#include "User/RTOS/imu_task.hpp"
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
platform::LatestValue<Nav26DebugSnapshot> nav26_debug_mailbox;

static_assert(std::atomic<bool>::is_always_lock_free);
std::atomic<bool> auto_without_remote_allowed{
    chassis_config::arbiter::ALLOW_AUTO_WITHOUT_REMOTE
};
std::atomic<bool> auto_handover_latched{false};
std::atomic<bool> auto_nav_rx_error_active{false};

// 静态收发对象放在文件作用域，避免增加 Comm_Service_Task（256 words）栈深。
protocol::Nav26Protocol nav26_protocol{protocol::Nav26Config{
    .max_linear_mps = chassis_config::nav26::MAX_LINEAR_MPS,
    .max_yaw_rad_s = chassis_config::nav26::MAX_YAW_RAD_S,
    .default_robot_hp = chassis_config::nav26::DEFAULT_ROBOT_HP,
    .default_robot_id = chassis_config::nav26::DEFAULT_ROBOT_ID,
    .default_game_progress = chassis_config::nav26::DEFAULT_GAME_PROGRESS,
    .default_hp_reason = chassis_config::nav26::DEFAULT_HP_REASON
}};
BspUsbVcp::RxPacket usb_rx_packet{};
std::array<uint8_t, protocol::Nav26Protocol::TX_FRAME_LEN> usb_tx_buffer{};
DR16Receiver::NormalizedRC last_rc{};
RemoteAutoHandover auto_handover{RemoteAutoHandoverConfig{
    .wheel_engage_threshold = chassis_config::nav26::WHEEL_ENGAGE_THRESHOLD,
    .wheel_release_threshold = chassis_config::nav26::WHEEL_RELEASE_THRESHOLD,
    .wheel_neutral_threshold = chassis_config::nav26::WHEEL_NEUTRAL_THRESHOLD,
    .engage_hold_ms = chassis_config::nav26::WHEEL_ENGAGE_HOLD_MS,
    .stick_center_threshold = chassis_config::nav26::STICK_CENTER_THRESHOLD
}};
protocol::HostInboundFrame usb_inbound_frame{};
protocol::HostOutboundSnapshot usb_outbound_snapshot{};
Nav26DebugSnapshot nav26_debug_scratch{};
uint32_t last_nav26_error_total = 0U;
uint32_t last_nav26_error_ms = 0U;
bool nav26_error_seen = false;

void publishNav26Diagnostics(
    const ChassisCommand& auto_cmd,
    bool auto_seen,
    bool auto_fresh,
    CommandSource active_source,
    uint32_t now_ms)
{
    const protocol::ProtocolStats stats = nav26_protocol.stats();
    const uint32_t rx_overflow = board::usbVcp().rxOverflowCount();
    const uint32_t error_total = stats.crc_errors + stats.frame_errors + rx_overflow;
    if (error_total != last_nav26_error_total)
    {
        last_nav26_error_total = error_total;
        last_nav26_error_ms = now_ms;
        nav26_error_seen = true;
    }

    const bool rx_err_recent =
        nav26_error_seen &&
        ((now_ms - last_nav26_error_ms) < chassis_config::nav26::RX_ERROR_HOLD_MS);
    auto_nav_rx_error_active.store(rx_err_recent, std::memory_order_release);

    nav26_debug_scratch.parsed_vx = auto_seen ? auto_cmd.velocity.vx : 0.0f;
    nav26_debug_scratch.parsed_vy = auto_seen ? auto_cmd.velocity.vy : 0.0f;
    nav26_debug_scratch.parsed_wz = auto_seen ? auto_cmd.velocity.wz : 0.0f;
    nav26_debug_scratch.last_valid_ms = auto_cmd.received_at_ms;
    nav26_debug_scratch.rx_frames = stats.rx_frames;
    nav26_debug_scratch.crc_errors = stats.crc_errors;
    nav26_debug_scratch.frame_errors = stats.frame_errors;
    nav26_debug_scratch.rx_bytes = board::usbVcp().rxBytesCount();
    nav26_debug_scratch.rx_overflow = rx_overflow;
    nav26_debug_scratch.active_source = active_source;
    nav26_debug_scratch.cmd_seen = auto_seen;
    nav26_debug_scratch.cmd_valid = auto_fresh && auto_cmd.enabled;
    nav26_debug_scratch.rx_error_active = rx_err_recent;
    nav26_debug_mailbox.publish(nav26_debug_scratch);
}

void pollUsbVcpRx()
{
    for (UBaseType_t i = 0; i < BspUsbVcp::QUEUE_LENGTH; ++i)
    {
        if (board::usbVcp().discardIfRxInterrupted())
        {
            nav26_protocol.reset();
            break;
        }
        if (!board::usbVcp().receive(usb_rx_packet, 0))
        {
            break;
        }
        if (board::usbVcp().discardIfRxInterrupted())
        {
            nav26_protocol.reset();
            break;
        }
        for (uint16_t j = 0; j < usb_rx_packet.length; ++j)
        {
            if (nav26_protocol.feedByte(
                    usb_rx_packet.data[j],
                    usb_rx_packet.received_at_ms,
                    usb_inbound_frame) &&
                usb_inbound_frame.chassis_cmd.has_value())
            {
                publishAutoChassisCommand(*usb_inbound_frame.chassis_cmd);
            }
        }
    }
}

bool updateRemoteAutoHandover(
    bool remote_fresh,
    bool remote_interrupted,
    bool remote_estop,
    uint32_t now_ms)
{
    const bool handover_active = auto_handover.update(RemoteAutoHandoverInput{
        .remote_fresh = remote_fresh && !remote_interrupted,
        .remote_estop = remote_estop,
        .s1_mid = (last_rc.s1 == DR16Receiver::SW_MID),
        .wheel = last_rc.wheel,
        .left_x = last_rc.left_x,
        .left_y = last_rc.left_y,
        .right_x = last_rc.right_x,
        .now_ms = now_ms
    });
    auto_handover_latched.store(handover_active, std::memory_order_release);
    return handover_active;
}

void sendUsbVcpFeedback(uint32_t now_ms, uint32_t& last_vcp_tx_ms, bool& vcp_tx_primed)
{
    if (!board::usbVcp().isConfigured())
    {
        vcp_tx_primed = false;
        return;
    }

    if (vcp_tx_primed &&
        (now_ms - last_vcp_tx_ms) < chassis_config::nav26::FEEDBACK_PERIOD_MS)
    {
        return;
    }

    usb_outbound_snapshot.heading = readImuHeading();
    usb_outbound_snapshot.now_ms = now_ms;
    const std::size_t tx_len =
        nav26_protocol.encodeFeedback(usb_outbound_snapshot, usb_tx_buffer);
    if (tx_len > 0U &&
        board::usbVcp().tryTransmit(
            std::span<const uint8_t>(usb_tx_buffer.data(), tx_len)))
    {
        last_vcp_tx_ms = now_ms;
        vcp_tx_primed = true;
    }
}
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

bool isAutoHandoverLatched()
{
    return auto_handover_latched.load(std::memory_order_acquire);
}

bool isAutoNavRxErrorActive()
{
    return auto_nav_rx_error_active.load(std::memory_order_acquire);
}

Nav26DebugSnapshot readNav26DebugSnapshot()
{
    Nav26DebugSnapshot snap{};
    (void)nav26_debug_mailbox.peek(snap);
    return snap;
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

    last_rc = {};
    auto_handover.reset();
    uint32_t last_vcp_tx_ms = 0U;
    bool vcp_tx_primed = false;

    GimbalCommand gimbal_command{};
    ShooterCommand shooter_command{};

    gimbal_mailbox.publish(gimbal_command);
    shooter_mailbox.publish(shooter_command);
    active_source_mailbox.publish(CommandSource::None);
    auto_handover_latched.store(false, std::memory_order_release);
    auto_nav_rx_error_active.store(false, std::memory_order_release);
    last_nav26_error_total = 0U;
    last_nav26_error_ms = 0U;
    nav26_error_seen = false;
    nav26_debug_scratch = {};
    nav26_debug_mailbox.publish(nav26_debug_scratch);

    const bool rx_started = board::remoteUart().startReceive();
    configASSERT(rx_started);
    const bool vcp_started = board::usbVcp().startReceive();
    configASSERT(vcp_started);

    constexpr uint32_t period_ticks = pdMS_TO_TICKS(5);
    static_assert(period_ticks > 0);

    ButtonDetector user_key{
        chassis_config::safety::KEY_DEBOUNCE_MS,
        chassis_config::safety::KEY_LONG_PRESS_MS
    };
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        // 1. 先排空串口遥控队列与 USB VCP 上位机接收队列，随后再取时，避免新帧时间戳晚于 now_ms。
        const auto rx = board::pollRemote();
        if (rx.interrupted)
        {
            // 仅在曾收到有效遥控帧的情况下锁存断流，避免未插遥控时的悬空引脚毛刺永久锁死无遥控自动模式。
            if (remote_seen)
            {
                remote_interrupted = true;
            }
            remote_cmd = {};
            last_rc = {};
            remote_seen = false;
            remote_estop = true;
            auto_handover.reset();
            auto_handover_latched.store(false, std::memory_order_release);
            remote_rx_mailbox.publish(TaskHeartbeat{});
        }
        else if (rx.received_at_ms)
        {
            const auto& rc = board::remote().getNormalizedRC();
            last_rc = rc;
            remote_interrupted = false;
            remote_seen = true;
            remote_estop = (rc.s2 != DR16Receiver::SW_MID);
            remote_cmd = chassis_remote::makeCommand(rc, *rx.received_at_ms);
            remote_rx_mailbox.publish(TaskHeartbeat{
                .last_ms = *rx.received_at_ms,
                .seen = true
            });
        }

        pollUsbVcpRx();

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

        // 3. 统一多源命令仲裁（遥控急停一票否决 > 遥控手操 > 滚轮锁存授权自动导航 > NoForce）。
        const bool remote_fresh =
            remote_seen &&
            ((now_ms - remote_cmd.received_at_ms) < chassis_config::timing::COMMAND_TIMEOUT_MS);
        const bool auto_fresh =
            auto_seen &&
            ((now_ms - auto_cmd.received_at_ms) < chassis_config::arbiter::AUTO_CMD_TIMEOUT_MS);

        const bool handover_active =
            updateRemoteAutoHandover(remote_fresh, remote_interrupted, remote_estop, now_ms);

        const ArbiterResult arbitrated = arbitrateChassisCommand(ArbiterInput{
            .remote_cmd = remote_cmd,
            .remote_fresh = remote_fresh,
            .remote_estop = remote_estop,
            .remote_handover_auto = handover_active,
            .auto_cmd = auto_cmd,
            .auto_fresh = auto_fresh,
            .allow_auto_without_remote =
                auto_without_remote_allowed.load(std::memory_order_acquire) &&
                !remote_interrupted
        });

        chassis_mailbox.publish(arbitrated);
        active_source_mailbox.publish(arbitrated.active_source);
        publishNav26Diagnostics(auto_cmd, auto_seen, auto_fresh, arbitrated.active_source, now_ms);

        // 4. 周期经 USB VCP 上行回报 14 字节保活帧（50 Hz）。
        sendUsbVcpFeedback(now_ms, last_vcp_tx_ms, vcp_tx_primed);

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
