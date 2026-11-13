#pragma once

#include <cstdint>
#include "User/BSP/bsp_can.hpp"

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
    explicit GM6020(uint8_t id) : id_(id) {}

    void setCurrentRaw(int16_t current)
    {
        if (current > 16384) current = 16384;
        if (current < -16384) current = -16384;
        target_current_ = current;
    }

    void setVoltageRaw(int16_t voltage);

    // 无参数调用保持原有的电流模式语义。
    uint32_t commandId() const
    {
        return id_ <= 4 ? 0x1FE : 0x2FE;
    }

    uint32_t commandId(ControlMode mode) const;

    // 创建本电机所属控制组的空白帧。
    // 数据区清零，不自动填入任何电机指令。
    CanFrame newFrame() const;
    CanFrame newFrame(ControlMode mode) const;

    // 根据帧 ID 选择电流或电压给定。
    // 只填写本电机的两个字节。
    bool writeCommandTo(CanFrame& frame) const;
    bool onFrame(const CanFrame& frame);

    const Feedback& feedback() const
    {
        return feedback_;
    }

private:
    uint8_t id_;

    // 两种给定独立保存，避免混用。
    int16_t target_current_ = 0;
    int16_t target_voltage_ = 0;

    Feedback feedback_{};
};
