#pragma once

#include <cstdint>
#include "User/BSP/bsp_can.hpp"

class M3508{
public:
    struct Feedback
    {
        uint16_t angle_raw = 0;  // 电机转子单圈角度，0～8191
        int16_t speed_rpm = 0;   // 减速前的转子转速
        int16_t current_raw = 0;
        uint8_t temperature = 0;
    };

    // id 是 C620 电调设置的 ID，范围 1～8。
    explicit M3508(uint8_t id) : id_(id) {}

    void setCurrentRaw(int16_t current)
    {
        if (current > 16384) current = 16384;
        if (current < -16384) current = -16384;

        target_current_ = current;
    }

    uint32_t commandId() const
    {
        return id_ <= 4 ? 0x200 : 0x1FF;
    }

    // 创建本电机所属控制组的空白电流控制帧。
    CanFrame newFrame() const;
    bool writeCommandTo(CanFrame& frame) const;
    bool onFrame(const CanFrame& frame);

    const Feedback& feedback() const
    {
        return feedback_;
    }

    // 适用于原装 P19 减速箱。
    float outputSpeedRpm() const
    {
        constexpr float ratio = 3591.0f / 187.0f;
        return feedback_.speed_rpm / ratio;
    }

private:
    uint8_t id_;
    int16_t target_current_ = 0;
    Feedback feedback_{};
};
