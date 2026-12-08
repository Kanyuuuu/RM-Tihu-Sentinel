#pragma once

#include <algorithm>
#include <cmath>

namespace ramp
{
struct Vec2
{
    float x = 0.0f;
    float y = 0.0f;
};

// 1D 标量斜坡：可用于旋转 wz、小陀螺提速、摩擦轮启停等。
// dt_s <= 0 或 max_rate <= 0 时保持 current 不变。
inline float step(float current, float target, float max_rate, float dt_s)
{
    if (!std::isfinite(dt_s) || dt_s <= 0.0f ||
        !std::isfinite(max_rate) || max_rate <= 0.0f)
    {
        return current;
    }

    const float max_step = max_rate * dt_s;
    return current + std::clamp(target - current, -max_step, max_step);
}

// 2D 矢量斜坡：保证合成变化率不超过 max_rate，且轨迹沿直线过渡。
// dt_s <= 0 或 max_rate <= 0 时保持 current 不变。
inline Vec2 step2D(Vec2 current, Vec2 target, float max_rate, float dt_s)
{
    if (!std::isfinite(dt_s) || dt_s <= 0.0f ||
        !std::isfinite(max_rate) || max_rate <= 0.0f)
    {
        return current;
    }

    const float dx = target.x - current.x;
    const float dy = target.y - current.y;
    const float dist = std::hypot(dx, dy);
    const float max_step = max_rate * dt_s;
    if (dist <= max_step)
    {
        return target;
    }

    const float scale = max_step / dist;
    return {current.x + dx * scale, current.y + dy * scale};
}
}  // namespace ramp
