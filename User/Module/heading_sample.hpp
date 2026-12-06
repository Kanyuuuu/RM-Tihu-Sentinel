#pragma once
#include <cmath>
#include <cstdint>

struct HeadingSample
{
    float yaw_rad{};
    float gyro_z_rad_s{};
    uint32_t sample_ms{};
    bool valid{};

    bool fresh(uint32_t now_ms, uint32_t timeout_ms) const
    {
        return valid && std::isfinite(yaw_rad) && std::isfinite(gyro_z_rad_s) &&
               now_ms - sample_ms < timeout_ms;
    }
};
