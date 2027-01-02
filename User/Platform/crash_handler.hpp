#pragma once

#include <stdint.h>

#ifdef __cplusplus
#include "User/Module/fault_record.hpp"
#include "User/Platform/build_info.hpp"

extern "C" {
#endif

// C / 中断 / FreeRTOS 钩子入口（写入 CCMRAM .noinit 后，在线调试断点停机、脱机软复位落盘）。
void crashHandlerOnHardFault(void);
void crashHandlerOnMemManage(void);
void crashHandlerOnBusFault(void);
void crashHandlerOnUsageFault(void);
void crashHandlerOnStackOverflow(const char* task_name);
void crashHandlerOnMallocFailed(void);
void crashHandlerOnAssert(const char* file, uint32_t line);
void crashHandlerOnErrorHandler(uint32_t caller_lr);

#ifdef __cplusplus
}  // extern "C"

struct BootDiagnostics
{
    const build_info::BuildInfo* build = nullptr;
    fault_record::ResetCause reset_cause = fault_record::ResetCause::Unknown;
    uint32_t rcc_csr_raw = 0U;
    uint32_t boot_count = 0U;
    uint32_t session_crash_count = 0U;
    uint32_t flash_valid_count = 0U;
    uint32_t flash_corrupt_count = 0U;
    uint32_t flash_next_free_slot = fault_record::INVALID_SLOT;
    bool flash_log_full = false;
    bool persisted_this_boot = false;
    bool persist_failed = false;
    bool has_latest_fault = false;
    fault_record::FaultRecord latest_fault{};
};

struct RuntimeDiagnostics
{
    uint32_t updated_at_ms = 0U;
    uint32_t chassis_no_delay_count = 0U;
    uint16_t chassis_stack_free_words = 0U;
    uint16_t comm_stack_free_words = 0U;
    uint16_t imu_stack_free_words = 0U;
    uint16_t safety_stack_free_words = 0U;
    uint16_t vofa_stack_free_words = 0U;
};

extern BootDiagnostics g_boot_diagnostics;
extern RuntimeDiagnostics g_runtime_diagnostics;

void crashHandlerInitOnBoot();
void crashHandlerUpdateRuntimeDiagnostics(uint32_t now_ms, uint32_t chassis_no_delay_count);
bool crashHandlerEraseFlashLog();
const BootDiagnostics& bootDiagnostics();
const RuntimeDiagnostics& runtimeDiagnostics();
#endif
