#pragma once

#include <cstdint>
#include "User/BSP/can_bus.hpp"

class GM6020
{
public:
    enum class ControlMode : uint8_t
    {
        Current,
        Voltage
    };

    struct Feedback
    {
        uint16_t angle_raw = 0;
        int16_t speed_rpm = 0;
        int16_t current_raw = 0;
        uint8_t temperature = 0;
    };

    // id 对应电机拨码设置，范围 1～7。
    explicit constexpr GM6020(uint8_t id) : id_(id) {}

    constexpr bool hasValidId() const { return id_ >= 1 && id_ <= 7; }
    constexpr uint32_t feedbackId() const { return 0x204u + id_; }

    // 无参数调用保持原有的电流模式语义。
    constexpr uint32_t commandId() const
    {
        return id_ <= 4 ? 0x1FE : 0x2FE;
    }

    uint32_t commandId(ControlMode mode) const;

    // 创建本电机所属控制组的空白帧。
    // 数据区清零，不自动填入任何电机指令。
    CanFrame newFrame() const;
    CanFrame newFrame(ControlMode mode) const;

    bool writeCurrentTo(CanFrame& frame, int16_t current_raw) const;
    bool writeVoltageTo(CanFrame& frame, int16_t voltage_raw) const;
    // 校验帧并更新 feedback_；返回 false 时保留上一份反馈。
    bool parseFeedbackFrame(const CanFrame& frame);

    const Feedback& feedback() const
    {
        return feedback_;
    }

private:
    bool writeValueTo(CanFrame& frame, ControlMode mode, int16_t value_raw) const;

    uint8_t id_;
    Feedback feedback_{};
};
