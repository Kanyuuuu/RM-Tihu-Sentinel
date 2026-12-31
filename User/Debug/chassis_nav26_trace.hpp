#pragma once

#include <iterator>
#include <limits>
#include <optional>

#include "User/App/board.hpp"
#include "User/RTOS/comm_service_task.hpp"

inline void publishChassisNav26(const Nav26DebugSnapshot& nav,
                                const std::optional<ChassisVelocity>& wheel,
                                uint32_t now_ms)
{
    const float missing = std::numeric_limits<float>::quiet_NaN();
    const float age_ms = nav.cmd_seen
        ? static_cast<float>(now_ms - nav.last_valid_ms)
        : missing;

    const float channels[] = {
        nav.parsed_vx,                               // CH0 解析后的有效 vx，m/s
        nav.parsed_vy,                               // CH1 解析后的有效 vy，m/s
        nav.parsed_wz,                               // CH2 解析后的有效 wz，rad/s
        nav.cmd_valid ? 1.0f : 0.0f,                 // CH3 上位机命令是否新鲜有效（0/1）
        static_cast<float>(nav.active_source),       // CH4 仲裁来源（0 None / 1 Remote / 2 AutoNav）
        static_cast<float>(nav.rx_frames),           // CH5 累计解析成功帧数
        static_cast<float>(nav.crc_errors),          // CH6 累计 CRC8 校验失败次数
        static_cast<float>(nav.frame_errors),        // CH7 累计非法载荷被拒次数
        static_cast<float>(nav.rx_bytes),            // CH8 USB VCP 累计收到字节数
        static_cast<float>(nav.rx_overflow),         // CH9 USB VCP 接收队列溢出次数
        age_ms,                                      // CH10 距上一帧有效解析时间，ms
        wheel ? wheel->vx : missing                  // CH11 四轮正解实测前向速度，m/s
    };
    static_assert(std::size(channels) == Vofa::CHANNEL_COUNT);
    board::vofa().setChannels(0, channels);
}
