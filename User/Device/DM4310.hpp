#pragma once

#include "User/BSP/bsp_can.hpp"

// DM-J4310-2EC，经典 CAN 标准帧。每台电机使用本总线上独占的 Master ID。
class DM4310
{
public:
    // 与调试助手中已设置的控制模式保持一致。枚举值是控制帧 ID 的偏移。
    enum class Mode : uint16_t
    {
        Mit = 0x000, PositionVelocity = 0x100, Velocity = 0x200, PositionForce = 0x300
    };

    struct Config
    {
        uint16_t motor_id = 0xFFFF;        // 必填，使用驱动器的 ESC_ID
        uint16_t master_id = 0;            // MST_ID
        Mode mode = Mode::Mit;
        // 协议映射量程。请与驱动器 PMAX / VMAX / TMAX 的实际设置一致。
        float p_max_rad = 12.5f;
        float v_max_rad_s = 30.0f;
        float t_max_nm = 10.0f;
    };

    struct MitCommand
    {
        float position_rad = 0;
        float velocity_rad_s = 0;
        float kp = 0;
        float kd = 0;
        float torque_nm = 0;               // 前馈扭矩
    };

    enum class Action : uint8_t
    {
        ClearFault = 0xFB, Enable = 0xFC, Disable = 0xFD, SaveZero = 0xFE
    };

    struct Feedback
    {
        uint8_t status = 0;                // D[0] 高四位：0 失能，1 使能，其他见手册
        float position_rad = 0;
        float velocity_rad_s = 0;
        float torque_nm = 0;
        uint8_t mos_temperature_c = 0;
        uint8_t rotor_temperature_c = 0;
    };

    explicit constexpr DM4310(Config config) : config_(config) {}
    bool validConfig() const;
    constexpr uint32_t feedbackId() const { return config_.master_id; }

    // 仅构造待发送帧。配置、模式或参数无效时返回 false 并保留 out。
    [[nodiscard]] bool makeActionFrame(CanFrame& out, Action action) const;
    // 单独读取状态时使用。正常控制帧本身已触发反馈。
    [[nodiscard]] bool makeStatusRequest(CanFrame& out) const;
    [[nodiscard]] bool makeMitFrame(CanFrame& out, const MitCommand& command) const;
    [[nodiscard]] bool makePositionVelocityFrame(CanFrame& out, float position_rad,
                                                 float speed_limit_rad_s) const;
    [[nodiscard]] bool makeVelocityFrame(CanFrame& out, float velocity_rad_s) const;
    // 限速 0～100 rad/s，电流上限为最大相电流的比例（0～1）。
    [[nodiscard]] bool makePositionForceFrame(CanFrame& out, float position_rad,
                                              float speed_limit_rad_s, float current_fraction) const;

    // 在控制或查询后的状态回包上调用。feedback() 在首次解析成功后有效。
    bool parseFeedbackFrame(const CanFrame& frame);
    const Feedback& feedback() const { return feedback_; }

private:
    constexpr uint32_t commandId() const
    {
        return config_.motor_id + static_cast<uint16_t>(config_.mode);
    }

    Config config_;
    Feedback feedback_{};
};
