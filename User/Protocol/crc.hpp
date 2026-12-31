#pragma once

#include <cstdint>
#include <span>

namespace protocol::crc
{
// 与 RoboMaster 裁判系统及队友 firmware/modules/common/crc.{h,c} 完全同源的反射 CRC 参数。
inline constexpr uint8_t CRC8_INIT = 0xFFU;
inline constexpr uint8_t CRC8_POLY = 0x8CU;     // x^8 + x^5 + x^4 + 1 位反转

inline constexpr uint16_t CRC16_INIT = 0xFFFFU;
inline constexpr uint16_t CRC16_POLY = 0x8408U; // CCITT 0x1021 位反转

uint8_t updateCrc8(uint8_t crc, std::span<const uint8_t> data);
uint8_t calcCrc8(std::span<const uint8_t> data);

uint16_t updateCrc16(uint16_t crc, std::span<const uint8_t> data);
uint16_t calcCrc16(std::span<const uint8_t> data);
}  // namespace protocol::crc
