#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "User/Protocol/host_contract.hpp"

namespace protocol
{
struct Nav26Config
{
    float max_linear_mps = 2.0f;
    float max_yaw_rad_s = 6.0f;
    uint16_t default_robot_hp = 400U;
    uint8_t default_robot_id = 107U;      // 107 = 蓝方哨兵（上位机映射为 1）
    uint8_t default_game_progress = 4U;   // 4 = 比赛中
    uint8_t default_hp_reason = 0U;
};

// WHUT-RMers/26Navigation 上下位机串口/USB VCP 协议适配器（纯逻辑、零 HAL/RTOS、零动态分配）。
// 下行 23B（0x19 + vx/vy/wz int32*1000 + yaw/pitch float + fire uint8 + CRC8-0x07）。
// 上行 14B（0x91 + yaw/pitch float + robot_hp uint16 + robot_id uint8 + packed uint8 + CRC8-0x07）。
class Nav26Protocol final : public IHostProtocol
{
public:
    static constexpr uint8_t SOF_RX = 0x19U;
    static constexpr uint8_t SOF_TX = 0x91U;

    static constexpr std::size_t RX_FRAME_LEN = 23U;
    static constexpr std::size_t TX_FRAME_LEN = 14U;

    static constexpr uint8_t CRC8_INIT = 0x00U;
    static constexpr uint8_t CRC8_POLY = 0x07U;

    // 原始毫米/毫弧度速度合理性上界（±50 m/s 或 ±50 rad/s），用于拦截偶发通过 8 位 CRC 的噪声帧。
    static constexpr int32_t MAX_RAW_SPEED_MILLI = 50000;

    struct CommandWireData
    {
        float vx = 0.0f;
        float vy = 0.0f;
        float wz = 0.0f;
        float yaw_set = 0.0f;
        float pitch_set = 0.0f;
        uint8_t fire = 0U;
    };

    struct FeedbackWireData
    {
        float yaw = 0.0f;
        float pitch = 0.0f;
        uint16_t robot_hp = 0U;
        uint8_t robot_id = 0U;
        uint8_t game_progress = 0U;
        uint8_t hp_deduction_reason = 0U;
    };

    Nav26Protocol() = default;
    explicit Nav26Protocol(const Nav26Config& config);

    bool feedByte(uint8_t byte, uint32_t rx_ms, HostInboundFrame& out) override;
    std::size_t encodeFeedback(
        const HostOutboundSnapshot& snapshot,
        std::span<uint8_t> out_buffer) override;
    ProtocolStats stats() const override { return stats_; }
    void reset() override;

    // 最近一次有效下行帧中的云台与开火字段（当前底盘直连模式仅保存供诊断/后续扩展）。
    float lastYawSet() const { return last_yaw_set_; }
    float lastPitchSet() const { return last_pitch_set_; }
    uint8_t lastFireFlag() const { return last_fire_; }

    // 与 26Navigation uart.hpp 完全一致的 MSB-first CRC8（初值 0x00，多项式 0x07）。
    static uint8_t calcCrc8Poly07(std::span<const uint8_t> data);

    // 供主机单元测试与联调脚本使用的对称编解码接口。
    static std::size_t encodeCommand(
        const CommandWireData& data,
        std::span<uint8_t> out_buffer);
    static bool decodeFeedback(
        std::span<const uint8_t> frame,
        FeedbackWireData& out);

private:
    bool decodePayload(uint32_t rx_ms, HostInboundFrame& out);
    void rescanAfterError();

    Nav26Config config_{};
    std::array<uint8_t, RX_FRAME_LEN> rx_buf_{};
    std::size_t rx_len_ = 0U;
    ProtocolStats stats_{};

    float last_yaw_set_ = 0.0f;
    float last_pitch_set_ = 0.0f;
    uint8_t last_fire_ = 0U;
};
}  // namespace protocol
