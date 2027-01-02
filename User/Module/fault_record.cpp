#include "User/Module/fault_record.hpp"

#include <cstring>

#include "User/Protocol/crc.hpp"

namespace fault_record
{
namespace
{
template <typename T>
uint16_t computePayloadCrc16(const T& obj)
{
    const auto* bytes = reinterpret_cast<const uint8_t*>(&obj);
    return protocol::crc::calcCrc16(
        std::span<const uint8_t>(bytes + CRC_COVERED_OFFSET, sizeof(T) - CRC_COVERED_OFFSET));
}
}  // namespace

ResetCause decodeResetCause(uint32_t rcc_csr)
{
    if ((rcc_csr & CSR_IWDGRSTF) != 0U)
    {
        return ResetCause::WatchdogIwdg;
    }
    if ((rcc_csr & CSR_WWDGRSTF) != 0U)
    {
        return ResetCause::WatchdogWwdg;
    }
    if ((rcc_csr & CSR_SFTRSTF) != 0U)
    {
        return ResetCause::Software;
    }
    if ((rcc_csr & CSR_LPWRRSTF) != 0U)
    {
        return ResetCause::LowPower;
    }
    // 电池首次接入时硬件会同时置位 PORRSTF 与 BORRSTF；必须先判 PowerOn，避免误记为运行欠压。
    if ((rcc_csr & CSR_PORRSTF) != 0U)
    {
        return ResetCause::PowerOn;
    }
    if ((rcc_csr & CSR_BORRSTF) != 0U)
    {
        return ResetCause::BrownOut;
    }
    if ((rcc_csr & CSR_PINRSTF) != 0U)
    {
        return ResetCause::PinReset;
    }
    return ResetCause::Unknown;
}

void copyShortName(char (&dst)[NAME_CAPACITY], const char* src)
{
    std::memset(dst, 0, sizeof(dst));
    if (src == nullptr)
    {
        return;
    }

    const char* base = src;
    for (const char* p = src; *p != '\0'; ++p)
    {
        if (*p == '/' || *p == '\\')
        {
            base = p + 1;
        }
    }

    for (std::size_t i = 0U; i < (NAME_CAPACITY - 1U) && base[i] != '\0'; ++i)
    {
        dst[i] = base[i];
    }
}

void sealRecord(FaultRecord& rec)
{
    rec.magic = RECORD_MAGIC;
    rec.version = RECORD_VERSION;
    rec.crc16 = computePayloadCrc16(rec);
}

bool verifyRecord(const FaultRecord& rec)
{
    if (rec.magic != RECORD_MAGIC || rec.version != RECORD_VERSION)
    {
        return false;
    }
    return rec.crc16 == computePayloadCrc16(rec);
}

void sealNoInitSlot(NoInitSlot& slot)
{
    slot.magic = NOINIT_MAGIC;
    slot.version = NOINIT_VERSION;
    slot.crc16 = computePayloadCrc16(slot);
}

bool verifyNoInitSlot(const NoInitSlot& slot)
{
    if (slot.magic != NOINIT_MAGIC || slot.version != NOINIT_VERSION)
    {
        return false;
    }
    return slot.crc16 == computePayloadCrc16(slot);
}

void writeCrashToNoInitSlot(NoInitSlot& slot, const FaultRecord& crash)
{
    if (!verifyNoInitSlot(slot))
    {
        std::memset(&slot, 0, sizeof(slot));
    }

    slot.record = crash;
    sealRecord(slot.record);
    slot.pending = 1U;
    ++slot.session_crash_count;
    sealNoInitSlot(slot);
}

bool isErasedSlot(std::span<const uint8_t> slot_bytes)
{
    if (slot_bytes.size() != RECORD_SIZE)
    {
        return false;
    }
    for (const uint8_t byte : slot_bytes)
    {
        if (byte != 0xFFU)
        {
            return false;
        }
    }
    return true;
}

FlashLogScanResult scanFlashLog(std::span<const uint8_t> sector_bytes)
{
    FlashLogScanResult res{};
    res.total_slots = static_cast<uint32_t>(sector_bytes.size() / RECORD_SIZE);
    uint32_t highest_non_erased_plus_one = 0U;

    for (uint32_t i = 0U; i < res.total_slots; ++i)
    {
        const auto slot_bytes = sector_bytes.subspan(
            static_cast<std::size_t>(i) * RECORD_SIZE, RECORD_SIZE);
        if (isErasedSlot(slot_bytes))
        {
            continue;
        }

        highest_non_erased_plus_one = i + 1U;
        FaultRecord rec{};
        std::memcpy(&rec, slot_bytes.data(), sizeof(rec));
        if (verifyRecord(rec))
        {
            ++res.valid_count;
            res.latest_record = rec;
            res.last_seq = rec.seq;
            res.has_latest = true;
        }
        else
        {
            ++res.corrupt_count;
        }
    }

    for (uint32_t j = highest_non_erased_plus_one; j < res.total_slots; ++j)
    {
        const auto slot_bytes = sector_bytes.subspan(
            static_cast<std::size_t>(j) * RECORD_SIZE, RECORD_SIZE);
        if (isErasedSlot(slot_bytes))
        {
            res.next_free_slot = j;
            break;
        }
    }

    return res;
}

BootProcessResult processBoot(
    NoInitSlot& slot,
    uint32_t rcc_csr,
    uint32_t git_sha,
    bool git_dirty,
    bool is_release,
    const FlashLogScanResult& flash_scan)
{
    BootProcessResult res{};
    res.reset_cause = decodeResetCause(rcc_csr);

    if (verifyNoInitSlot(slot))
    {
        ++slot.boot_count;
    }
    else
    {
        std::memset(&slot, 0, sizeof(slot));
        slot.boot_count = 1U;
    }

    if (slot.pending != 0U && verifyRecord(slot.record))
    {
        res.record_to_persist = slot.record;
        res.record_to_persist.reset_cause = static_cast<uint8_t>(res.reset_cause);
        res.record_to_persist.rcc_csr = rcc_csr;
        res.record_to_persist.seq = flash_scan.last_seq + 1U;
        sealRecord(res.record_to_persist);
        res.should_persist_to_flash = true;
        slot.pending = 0U;
    }
    else if (res.reset_cause == ResetCause::WatchdogIwdg ||
             res.reset_cause == ResetCause::WatchdogWwdg ||
             res.reset_cause == ResetCause::BrownOut)
    {
        std::memset(&res.record_to_persist, 0, sizeof(res.record_to_persist));
        res.record_to_persist.kind = static_cast<uint8_t>(
            (res.reset_cause == ResetCause::BrownOut)
                ? CrashKind::BrownOutReset
                : CrashKind::WatchdogReset);
        res.record_to_persist.reset_cause = static_cast<uint8_t>(res.reset_cause);
        res.record_to_persist.flags = static_cast<uint8_t>(
            (git_dirty ? FLAG_GIT_DIRTY : 0U) |
            (is_release ? FLAG_IS_RELEASE : 0U));
        res.record_to_persist.git_sha = git_sha;
        res.record_to_persist.rcc_csr = rcc_csr;
        res.record_to_persist.seq = flash_scan.last_seq + 1U;
        sealRecord(res.record_to_persist);
        res.should_persist_to_flash = true;
        ++slot.session_crash_count;
    }

    sealNoInitSlot(slot);
    res.boot_count = slot.boot_count;
    res.session_crash_count = slot.session_crash_count;
    return res;
}
}  // namespace fault_record
