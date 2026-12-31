#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "User/Algorithm/chassis_odometry.hpp"
#include "User/Control/power_limiter.hpp"
#include "User/Module/chassis.hpp"
#include "User/Module/chassis_command.hpp"
#include "User/Module/command_arbiter.hpp"
#include "User/Module/gimbal_yaw_sample.hpp"
#include "User/Module/heading_sample.hpp"

namespace protocol
{
// 带独立时间戳的上位机功率约束样本，便于控制层检测断流回退。
struct HostPowerSample
{
    power_limiter::PowerInput input{};
    uint32_t sample_ms = 0U;
    bool valid = false;

    bool fresh(uint32_t now_ms, uint32_t timeout_ms) const
    {
        return valid && ((now_ms - sample_ms) < timeout_ms);
    }
};

// 下位机统一入站语义：每份外部协议只填充自身包含的字段，其余保持 std::nullopt。
struct HostInboundFrame
{
    uint32_t received_at_ms = 0U;
    uint8_t msg_id = 0U;
    uint8_t seq = 0U;
    std::optional<ChassisCommand> chassis_cmd{};
    std::optional<GimbalYawSample> gimbal_yaw{};
    std::optional<HostPowerSample> power{};
    bool reset_odometry = false;
};

// 下位机统一出站状态快照：供各协议适配器编码回报帧。
struct HostOutboundSnapshot
{
    ChassisStatus status{};
    OdometryState odometry{};
    HeadingSample heading{};
    uint32_t now_ms = 0U;
    bool remote_online = false;
    CommandSource active_source = CommandSource::None;
    bool host_cmd_timeout = false;
};

struct ProtocolStats
{
    uint32_t rx_frames = 0U;
    uint32_t crc_errors = 0U;
    uint32_t frame_errors = 0U;
    uint32_t seq_drops = 0U;
    uint32_t tx_frames = 0U;
};

// 外部上位机协议统一抽象（纯逻辑、零 HAL/RTOS、零动态分配）。
class IHostProtocol
{
public:
    virtual ~IHostProtocol() = default;

    // 逐字节喂入接收流；当完成一帧合法解码时写入 out 并返回 true。
    virtual bool feedByte(uint8_t byte, uint32_t rx_ms, HostInboundFrame& out) = 0;

    // 编码状态回报帧写入 out_buffer；返回写入字节数（缓冲不足或单向协议返回 0）。
    virtual std::size_t encodeFeedback(
        const HostOutboundSnapshot& snapshot,
        std::span<uint8_t> out_buffer) = 0;

    virtual ProtocolStats stats() const = 0;

    // 断流/溢出时清空半包缓存（保留统计计数）。
    virtual void reset() = 0;

    // 批量喂入辅助函数，返回本批成功解码的帧数。
    template <typename Callback>
    std::size_t feedBytes(std::span<const uint8_t> bytes, uint32_t rx_ms, Callback&& on_frame)
    {
        std::size_t count = 0U;
        HostInboundFrame frame{};
        for (const uint8_t byte : bytes)
        {
            if (feedByte(byte, rx_ms, frame))
            {
                on_frame(frame);
                ++count;
            }
        }
        return count;
    }
};
}  // namespace protocol
