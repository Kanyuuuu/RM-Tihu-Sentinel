#include "User/Protocol/crc.hpp"

#include <array>

namespace protocol::crc
{
namespace
{
constexpr std::array<uint8_t, 256> makeCrc8Table()
{
    std::array<uint8_t, 256> table{};
    for (uint32_t i = 0; i < 256; ++i)
    {
        uint8_t crc = static_cast<uint8_t>(i);
        for (int bit = 0; bit < 8; ++bit)
        {
            if ((crc & 0x01U) != 0U)
            {
                crc = static_cast<uint8_t>((crc >> 1) ^ CRC8_POLY);
            }
            else
            {
                crc = static_cast<uint8_t>(crc >> 1);
            }
        }
        table[i] = crc;
    }
    return table;
}

constexpr std::array<uint16_t, 256> makeCrc16Table()
{
    std::array<uint16_t, 256> table{};
    for (uint32_t i = 0; i < 256; ++i)
    {
        uint16_t crc = static_cast<uint16_t>(i);
        for (int bit = 0; bit < 8; ++bit)
        {
            if ((crc & 0x0001U) != 0U)
            {
                crc = static_cast<uint16_t>((crc >> 1) ^ CRC16_POLY);
            }
            else
            {
                crc = static_cast<uint16_t>(crc >> 1);
            }
        }
        table[i] = crc;
    }
    return table;
}

constexpr auto CRC8_TABLE = makeCrc8Table();
constexpr auto CRC16_TABLE = makeCrc16Table();
}  // namespace

uint8_t updateCrc8(uint8_t crc, std::span<const uint8_t> data)
{
    for (const uint8_t byte : data)
    {
        crc = CRC8_TABLE[static_cast<uint8_t>(crc ^ byte)];
    }
    return crc;
}

uint8_t calcCrc8(std::span<const uint8_t> data)
{
    return updateCrc8(CRC8_INIT, data);
}

uint16_t updateCrc16(uint16_t crc, std::span<const uint8_t> data)
{
    for (const uint8_t byte : data)
    {
        const uint8_t idx = static_cast<uint8_t>((crc ^ byte) & 0xFFU);
        crc = static_cast<uint16_t>((crc >> 8) ^ CRC16_TABLE[idx]);
    }
    return crc;
}

uint16_t calcCrc16(std::span<const uint8_t> data)
{
    return updateCrc16(CRC16_INIT, data);
}
}  // namespace protocol::crc
