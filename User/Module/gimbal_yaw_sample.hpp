#pragma once

#include <cmath>
#include <cstdint>

// 云台相对底盘偏航角传感器样本，与 ChassisCommand（控制意图）分离以支持独立超时检测。
struct GimbalYawSample
{
    float yaw_rel_rad = 0.0f;  // 云台正前方相对底盘车头的偏航角，逆时针为正，rad
    uint32_t sample_ms = 0U;   // 最近一次云台角度反馈时间戳，ms
    bool valid = false;

    bool fresh(uint32_t now_ms, uint32_t timeout_ms) const
    {
        return valid && std::isfinite(yaw_rel_rad) &&
               ((now_ms - sample_ms) < timeout_ms);
    }
};
