#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace fault_record
{
// STM32F407 RCC->CSR 复位标志位（RM0090，前缀避开 CMSIS RCC_CSR_* 宏）。
inline constexpr uint32_t CSR_BORRSTF = 1U << 25;
inline constexpr uint32_t CSR_PINRSTF = 1U << 26;
inline constexpr uint32_t CSR_PORRSTF = 1U << 27;
inline constexpr uint32_t CSR_SFTRSTF = 1U << 28;
inline constexpr uint32_t CSR_IWDGRSTF = 1U << 29;
inline constexpr uint32_t CSR_WWDGRSTF = 1U << 30;
inline constexpr uint32_t CSR_LPWRRSTF = 1U << 31;

enum class ResetCause : uint8_t
{
    Unknown = 0U,
    PowerOn,
    BrownOut,
    WatchdogIwdg,
    WatchdogWwdg,
    Software,
    PinReset,
    LowPower
};

enum class CrashKind : uint8_t
{
    None = 0U,
    HardFault,
    MemManage,
    BusFault,
    UsageFault,
    StackOverflow,
    MallocFailed,
    AssertFailed,
    ErrorHandler,
    WatchdogReset,
    BrownOutReset
};

inline constexpr uint8_t FLAG_FROM_PSP = 1U << 0;
inline constexpr uint8_t FLAG_GIT_DIRTY = 1U << 1;
inline constexpr uint8_t FLAG_IS_RELEASE = 1U << 2;

inline constexpr uint32_t RECORD_MAGIC = 0x524D464CU;   // "RMFL"
inline constexpr uint16_t RECORD_VERSION = 1U;
inline constexpr uint32_t NOINIT_MAGIC = 0x524D4E49U;   // "RMNI"
inline constexpr uint16_t NOINIT_VERSION = 1U;

inline constexpr std::size_t RECORD_SIZE = 128U;
inline constexpr std::size_t NAME_CAPACITY = 40U;
inline constexpr std::size_t CRC_COVERED_OFFSET = 8U;
inline constexpr uint32_t INVALID_SLOT = 0xFFFFFFFFU;

// 固定 128 B 崩溃记录（保持平凡默认构造，避免污染 .noinit 段语义）。
struct FaultRecord
{
    uint32_t magic;
    uint16_t version;
    uint16_t crc16;
    uint32_t seq;
    uint8_t kind;
    uint8_t reset_cause;
    uint8_t flags;
    uint8_t reserved0;
    uint32_t git_sha;
    uint32_t uptime_ms;
    uint32_t rcc_csr;
    uint32_t pc;
    uint32_t lr;
    uint32_t xpsr;
    uint32_t sp;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t icsr;
    uint32_t r0;
    uint32_t r1;
    uint32_t r2;
    uint32_t r3;
    uint32_t r12;
    uint32_t line;
    char name[NAME_CAPACITY];
};

static_assert(sizeof(FaultRecord) == RECORD_SIZE);
static_assert(alignof(FaultRecord) == 4U);
static_assert(std::is_trivially_copyable_v<FaultRecord>);
static_assert(std::is_trivially_default_constructible_v<FaultRecord>);

// 放在 CCMRAM .noinit 段的急救槽（跨复位保留，断电后由魔数+CRC 识别冷启动乱码）。
struct NoInitSlot
{
    uint32_t magic;
    uint16_t version;
    uint16_t crc16;
    uint32_t boot_count;
    uint32_t session_crash_count;
    uint8_t pending;
    uint8_t reserved[3];
    FaultRecord record;
};

static_assert(sizeof(NoInitSlot) == 148U);
static_assert(alignof(NoInitSlot) == 4U);
static_assert(std::is_trivially_copyable_v<NoInitSlot>);
static_assert(std::is_trivially_default_constructible_v<NoInitSlot>);

struct FlashLogScanResult
{
    uint32_t total_slots = 0U;
    uint32_t valid_count = 0U;
    uint32_t corrupt_count = 0U;
    uint32_t last_seq = 0U;
    uint32_t next_free_slot = INVALID_SLOT;
    bool has_latest = false;
    FaultRecord latest_record{};
};

struct BootProcessResult
{
    ResetCause reset_cause = ResetCause::Unknown;
    uint32_t boot_count = 0U;
    uint32_t session_crash_count = 0U;
    bool should_persist_to_flash = false;
    FaultRecord record_to_persist{};
};

ResetCause decodeResetCause(uint32_t rcc_csr);
void copyShortName(char (&dst)[NAME_CAPACITY], const char* src);

void sealRecord(FaultRecord& rec);
bool verifyRecord(const FaultRecord& rec);

void sealNoInitSlot(NoInitSlot& slot);
bool verifyNoInitSlot(const NoInitSlot& slot);
void writeCrashToNoInitSlot(NoInitSlot& slot, const FaultRecord& crash);

bool isErasedSlot(std::span<const uint8_t> slot_bytes);
FlashLogScanResult scanFlashLog(std::span<const uint8_t> sector_bytes);

BootProcessResult processBoot(
    NoInitSlot& slot,
    uint32_t rcc_csr,
    uint32_t git_sha,
    bool git_dirty,
    bool is_release,
    const FlashLogScanResult& flash_scan);
}  // namespace fault_record
