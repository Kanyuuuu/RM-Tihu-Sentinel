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
    explicit constexpr M3508(uint8_t id) : id_(id) {}

    constexpr bool hasValidId() const { return id_ >= 1 && id_ <= 8; }
    constexpr uint32_t feedbackId() const { return 0x200u + id_; }

    constexpr uint32_t commandId() const
    {
        return id_ <= 4 ? 0x200 : 0x1FF;
    }

    // 创建本电机所属控制组的空白电流控制帧。
    CanFrame newFrame() const;
    bool writeCurrentTo(CanFrame& frame, int16_t current_raw) const;
    // 校验帧并更新 feedback_；返回 false 时保留上一份反馈。
    bool parseFeedbackFrame(const CanFrame& frame);

    const Feedback& feedback() const
    {
        return feedback_;
    }

    // 原装 P19 减速箱传动比。
    static constexpr float GEAR_RATIO_P19 = 3591.0f / 187.0f;

    // 适用于原装 P19 减速箱。
    float outputSpeedRpm() const
    {
        return feedback_.speed_rpm / GEAR_RATIO_P19;
    }

private:
    uint8_t id_;
    Feedback feedback_{};
};
