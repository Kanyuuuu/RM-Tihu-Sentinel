#include "User/Platform/crash_handler.hpp"

#include <algorithm>
#include <cstring>

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "iwdg.h"
#include "stm32f4xx_hal.h"
#include "task.h"

#include "User/Platform/flash_fault_log.hpp"

extern "C" {
extern osThreadId_t Chassis_ControlHandle;
extern osThreadId_t Comm_ServiceHandle;
extern osThreadId_t IMUHandle;
extern osThreadId_t Safety_MonitorHandle;
extern osThreadId_t vofaTaskHandle;
}

// 位于 CCMRAM .noinit 段：无初始化器、跨软复位/看门狗保留、DMA 物理隔离。
__attribute__((section(".noinit"), used)) alignas(4)
fault_record::NoInitSlot g_noinit_crash_slot;

BootDiagnostics g_boot_diagnostics{};
RuntimeDiagnostics g_runtime_diagnostics{};

namespace
{
constexpr uint32_t SRAM1_START = 0x20000000U;
constexpr uint32_t SRAM1_END = 0x20020000U;
constexpr uint32_t EXCEPTION_FRAME_BYTES = 32U;

uint8_t buildFlags()
{
    const auto& info = build_info::current();
    return static_cast<uint8_t>(
        (info.git_dirty ? fault_record::FLAG_GIT_DIRTY : 0U) |
        (info.is_release ? fault_record::FLAG_IS_RELEASE : 0U));
}

fault_record::FaultRecord makeBaseRecord(fault_record::CrashKind kind)
{
    fault_record::FaultRecord rec{};
    std::memset(&rec, 0, sizeof(rec));
    rec.kind = static_cast<uint8_t>(kind);
    rec.flags = buildFlags();
    rec.git_sha = build_info::current().git_sha_u32;
    rec.uptime_ms = HAL_GetTick();
    rec.rcc_csr = RCC->CSR;
    return rec;
}

[[noreturn]] void finalizeCrashAndReset()
{
    __DSB();
    if ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U)
    {
        __BKPT(0);
        for (;;)
        {
        }
    }
    NVIC_SystemReset();
    for (;;)
    {
    }
}

[[noreturn]] void recordCpuFault(fault_record::CrashKind kind)
{
    __disable_irq();
    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;

    fault_record::FaultRecord rec = makeBaseRecord(kind);
    rec.cfsr = SCB->CFSR;
    rec.hfsr = SCB->HFSR;
    rec.mmfar = SCB->MMFAR;
    rec.bfar = SCB->BFAR;
    rec.icsr = SCB->ICSR;

    const bool from_thread = (SCB->ICSR & SCB_ICSR_RETTOBASE_Msk) != 0U;
    const uint32_t psp = __get_PSP();
    if (from_thread &&
        psp >= SRAM1_START &&
        psp <= (SRAM1_END - EXCEPTION_FRAME_BYTES) &&
        (psp & 3U) == 0U)
    {
        const auto* frame = reinterpret_cast<const uint32_t*>(psp);
        rec.flags = static_cast<uint8_t>(rec.flags | fault_record::FLAG_FROM_PSP);
        rec.sp = psp;
        rec.r0 = frame[0];
        rec.r1 = frame[1];
        rec.r2 = frame[2];
        rec.r3 = frame[3];
        rec.r12 = frame[4];
        rec.lr = frame[5];
        rec.pc = frame[6];
        rec.xpsr = frame[7];
    }
    else
    {
        rec.sp = __get_MSP();
    }

    fault_record::writeCrashToNoInitSlot(g_noinit_crash_slot, rec);
    finalizeCrashAndReset();
}

uint16_t queryStackFreeWords(osThreadId_t handle)
{
    if (handle == nullptr)
    {
        return 0U;
    }
    const UBaseType_t words =
        uxTaskGetStackHighWaterMark(reinterpret_cast<TaskHandle_t>(handle));
    return static_cast<uint16_t>(std::min<UBaseType_t>(words, 0xFFFFU));
}

void applyScanToDiagnostics(const fault_record::FlashLogScanResult& scan)
{
    g_boot_diagnostics.flash_valid_count = scan.valid_count;
    g_boot_diagnostics.flash_corrupt_count = scan.corrupt_count;
    g_boot_diagnostics.flash_next_free_slot = scan.next_free_slot;
    g_boot_diagnostics.flash_log_full = (scan.next_free_slot == fault_record::INVALID_SLOT);
    g_boot_diagnostics.has_latest_fault = scan.has_latest;
    if (scan.has_latest)
    {
        g_boot_diagnostics.latest_fault = scan.latest_record;
    }
    else
    {
        std::memset(&g_boot_diagnostics.latest_fault, 0, sizeof(g_boot_diagnostics.latest_fault));
    }
}
}  // namespace

extern "C" void crashHandlerOnHardFault(void)
{
    recordCpuFault(fault_record::CrashKind::HardFault);
}

extern "C" void crashHandlerOnMemManage(void)
{
    recordCpuFault(fault_record::CrashKind::MemManage);
}

extern "C" void crashHandlerOnBusFault(void)
{
    recordCpuFault(fault_record::CrashKind::BusFault);
}

extern "C" void crashHandlerOnUsageFault(void)
{
    recordCpuFault(fault_record::CrashKind::UsageFault);
}

extern "C" void crashHandlerOnStackOverflow(const char* task_name)
{
    __disable_irq();
    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;

    fault_record::FaultRecord rec = makeBaseRecord(fault_record::CrashKind::StackOverflow);
    rec.sp = __get_MSP();
    fault_record::copyShortName(rec.name, task_name);
    fault_record::writeCrashToNoInitSlot(g_noinit_crash_slot, rec);
    finalizeCrashAndReset();
}

extern "C" void crashHandlerOnMallocFailed(void)
{
    __disable_irq();
    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;

    fault_record::FaultRecord rec = makeBaseRecord(fault_record::CrashKind::MallocFailed);
    rec.sp = __get_MSP();
    fault_record::writeCrashToNoInitSlot(g_noinit_crash_slot, rec);
    finalizeCrashAndReset();
}

extern "C" void crashHandlerOnAssert(const char* file, uint32_t line)
{
    __disable_irq();
    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;

    fault_record::FaultRecord rec = makeBaseRecord(fault_record::CrashKind::AssertFailed);
    rec.sp = __get_MSP();
    rec.lr = reinterpret_cast<uint32_t>(__builtin_return_address(0));
    rec.line = line;
    fault_record::copyShortName(rec.name, file);
    fault_record::writeCrashToNoInitSlot(g_noinit_crash_slot, rec);
    finalizeCrashAndReset();
}

extern "C" void crashHandlerOnErrorHandler(uint32_t caller_lr)
{
    __disable_irq();
    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;

    fault_record::FaultRecord rec = makeBaseRecord(fault_record::CrashKind::ErrorHandler);
    rec.sp = __get_MSP();
    rec.lr = caller_lr;
    fault_record::writeCrashToNoInitSlot(g_noinit_crash_slot, rec);
    finalizeCrashAndReset();
}

void crashHandlerInitOnBoot()
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CCMDATARAMEN;
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk |
                  SCB_SHCSR_BUSFAULTENA_Msk |
                  SCB_SHCSR_USGFAULTENA_Msk;

    const uint32_t rcc_csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;

    fault_record::FlashLogScanResult scan = flash_fault_log::scanSector11();
    const auto& info = build_info::current();
    const fault_record::BootProcessResult boot_res = fault_record::processBoot(
        g_noinit_crash_slot,
        rcc_csr,
        info.git_sha_u32,
        info.git_dirty,
        info.is_release,
        scan);

    g_boot_diagnostics = {};
    g_boot_diagnostics.build = &info;
    g_boot_diagnostics.reset_cause = boot_res.reset_cause;
    g_boot_diagnostics.rcc_csr_raw = rcc_csr;
    g_boot_diagnostics.boot_count = boot_res.boot_count;
    g_boot_diagnostics.session_crash_count = boot_res.session_crash_count;

    if (boot_res.should_persist_to_flash)
    {
        if (scan.next_free_slot != fault_record::INVALID_SLOT)
        {
            (void)HAL_IWDG_Refresh(&hiwdg);
            const bool ok = flash_fault_log::appendRecordToSlot(
                scan.next_free_slot, boot_res.record_to_persist);
            (void)HAL_IWDG_Refresh(&hiwdg);
            if (ok)
            {
                g_boot_diagnostics.persisted_this_boot = true;
                scan = flash_fault_log::scanSector11();
            }
            else
            {
                g_boot_diagnostics.persist_failed = true;
            }
        }
        else
        {
            g_boot_diagnostics.flash_log_full = true;
        }
    }

    applyScanToDiagnostics(scan);

    // 若本次新崩溃因扇区已满或写入失败未能落盘，仍须在 RAM 中保留最新现场避免被掩盖。
    if (boot_res.should_persist_to_flash && !g_boot_diagnostics.persisted_this_boot)
    {
        g_boot_diagnostics.has_latest_fault = true;
        g_boot_diagnostics.latest_fault = boot_res.record_to_persist;
    }
}

void crashHandlerUpdateRuntimeDiagnostics(uint32_t now_ms, uint32_t chassis_no_delay)
{
    g_runtime_diagnostics.updated_at_ms = now_ms;
    g_runtime_diagnostics.chassis_no_delay_count = chassis_no_delay;
    g_runtime_diagnostics.chassis_stack_free_words = queryStackFreeWords(Chassis_ControlHandle);
    g_runtime_diagnostics.comm_stack_free_words = queryStackFreeWords(Comm_ServiceHandle);
    g_runtime_diagnostics.imu_stack_free_words = queryStackFreeWords(IMUHandle);
    g_runtime_diagnostics.safety_stack_free_words = queryStackFreeWords(Safety_MonitorHandle);
    g_runtime_diagnostics.vofa_stack_free_words = queryStackFreeWords(vofaTaskHandle);
}

bool crashHandlerEraseFlashLog()
{
    (void)HAL_IWDG_Refresh(&hiwdg);
    const bool ok = flash_fault_log::eraseSector11();
    (void)HAL_IWDG_Refresh(&hiwdg);

    const fault_record::FlashLogScanResult scan = flash_fault_log::scanSector11();
    applyScanToDiagnostics(scan);
    return ok;
}

const BootDiagnostics& bootDiagnostics()
{
    return g_boot_diagnostics;
}

const RuntimeDiagnostics& runtimeDiagnostics()
{
    return g_runtime_diagnostics;
}
