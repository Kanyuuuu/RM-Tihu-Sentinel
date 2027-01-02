#pragma once

#include <cstdint>

#include "User/Module/fault_record.hpp"

namespace flash_fault_log
{
inline constexpr uint32_t SECTOR_BASE_ADDR = 0x080E0000U;
inline constexpr uint32_t SECTOR_SIZE_BYTES = 128U * 1024U;
inline constexpr uint32_t TOTAL_SLOTS = SECTOR_SIZE_BYTES / fault_record::RECORD_SIZE;

fault_record::FlashLogScanResult scanSector11();
bool appendRecordToSlot(uint32_t slot_index, const fault_record::FaultRecord& record);
bool eraseSector11();
}  // namespace flash_fault_log
