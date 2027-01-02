#include "User/Platform/flash_fault_log.hpp"

#include <cstring>
#include <span>

#include "stm32f4xx_hal.h"

namespace flash_fault_log
{
namespace
{
constexpr uint32_t CLEAR_FLAGS_MASK =
    FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
    FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR;

constexpr uint32_t WORDS_PER_RECORD =
    static_cast<uint32_t>(fault_record::RECORD_SIZE / sizeof(uint32_t));

void flushDataCache()
{
    const bool dcache_enabled = (FLASH->ACR & FLASH_ACR_DCEN) != 0U;
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    if (dcache_enabled)
    {
        __HAL_FLASH_DATA_CACHE_ENABLE();
    }
    __DSB();
    __ISB();
}

const uint8_t* slotPtr(uint32_t slot_index)
{
    return reinterpret_cast<const uint8_t*>(
        SECTOR_BASE_ADDR + slot_index * static_cast<uint32_t>(fault_record::RECORD_SIZE));
}
}  // namespace

fault_record::FlashLogScanResult scanSector11()
{
    const auto* base = reinterpret_cast<const uint8_t*>(SECTOR_BASE_ADDR);
    return fault_record::scanFlashLog(std::span<const uint8_t>(base, SECTOR_SIZE_BYTES));
}

bool appendRecordToSlot(uint32_t slot_index, const fault_record::FaultRecord& record)
{
    if (slot_index >= TOTAL_SLOTS || !fault_record::verifyRecord(record))
    {
        return false;
    }

    const uint8_t* target = slotPtr(slot_index);
    if (!fault_record::isErasedSlot(
            std::span<const uint8_t>(target, fault_record::RECORD_SIZE)))
    {
        return false;
    }

    uint32_t words[WORDS_PER_RECORD]{};
    std::memcpy(words, &record, sizeof(words));

    const uint32_t base_addr = SECTOR_BASE_ADDR +
        slot_index * static_cast<uint32_t>(fault_record::RECORD_SIZE);

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }

    __HAL_FLASH_CLEAR_FLAG(CLEAR_FLAGS_MASK);

    bool ok = true;
    // 先写第 1..31 字，最后写第 0 字 magic 作为原子提交标记，防止中途掉电产生伪有效记录。
    for (uint32_t i = 1U; i < WORDS_PER_RECORD; ++i)
    {
        if (HAL_FLASH_Program(
                FLASH_TYPEPROGRAM_WORD,
                base_addr + i * static_cast<uint32_t>(sizeof(uint32_t)),
                words[i]) != HAL_OK)
        {
            ok = false;
            break;
        }
    }

    if (ok)
    {
        ok = (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, base_addr, words[0]) == HAL_OK);
    }

    (void)HAL_FLASH_Lock();
    flushDataCache();

    if (!ok)
    {
        return false;
    }

    return std::memcmp(target, words, sizeof(words)) == 0;
}

bool eraseSector11()
{
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }

    __HAL_FLASH_CLEAR_FLAG(CLEAR_FLAGS_MASK);

    FLASH_EraseInitTypeDef erase{};
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Sector = FLASH_SECTOR_11;
    erase.NbSectors = 1U;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    uint32_t sector_error = 0U;
    const HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &sector_error);

    (void)HAL_FLASH_Lock();
    flushDataCache();

    return (status == HAL_OK) && (sector_error == 0xFFFFFFFFU);
}
}  // namespace flash_fault_log
