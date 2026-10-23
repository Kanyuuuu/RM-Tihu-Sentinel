#pragma once

#include <cstdint>
#include "User/BSP/bsp_can.hpp"

class GM6020{
public:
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

    uint32_t commandId() const
    {
        return id_ <= 4 ? 0x1FE : 0x2FE;
    }

    bool packCommand(CanFrame& frame) const;
    bool onFrame(const CanFrame& frame);

    const Feedback& feedback() const
    {
        return feedback_;
    }

private:
    uint8_t id_;
    int16_t target_current_ = 0;
    Feedback feedback_{};
};

