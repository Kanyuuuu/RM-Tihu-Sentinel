#include "./bsp_can.hpp"
#include "can.h"
#include "User/Platform/sync.hpp"

#include <bit>
#include <iterator>

namespace
{
// 构造时只保存句柄，不操作硬件。
// 实例在进入 main 前建立，避免在 -fno-threadsafe-statics 下出现延迟构造竞态。
BspCan can1_instance{&hcan1};
BspCan can2_instance{&hcan2};
}

BspCan::StartResult BspCan::startBuses()
{
    // 两条总线的实例都须在打开中断前构造完毕。
    auto* const first = can1().hcan_;
    auto* const second = can2().hcan_;

    CAN_FilterTypeDef filter{};
    filter.FilterActivation = ENABLE;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.SlaveStartFilterBank = 14;

    filter.FilterBank = 0;
    if (HAL_CAN_ConfigFilter(first, &filter) != HAL_OK)
        return StartResult::Can1FilterFailed;

    filter.FilterBank = filter.SlaveStartFilterBank;
    if (HAL_CAN_ConfigFilter(second, &filter) != HAL_OK)
        return StartResult::Can2FilterFailed;

    if (HAL_CAN_Start(first) != HAL_OK)
        return StartResult::Can1StartFailed;
    if (HAL_CAN_Start(second) != HAL_OK)
        return StartResult::Can2StartFailed;

    constexpr uint32_t RX0_NOTIFICATIONS =
        CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN;
    if (HAL_CAN_ActivateNotification(first, RX0_NOTIFICATIONS) != HAL_OK)
        return StartResult::Can1RxNotificationFailed;
    if (HAL_CAN_ActivateNotification(second, RX0_NOTIFICATIONS) != HAL_OK)
        return StartResult::Can2RxNotificationFailed;

    return StartResult::Ok;
}

BspCan::BspCan(CAN_HandleTypeDef* hcan) : hcan_(hcan)
{
}

bool BspCan::sendFrame(const CanFrame& frame)
{
    return submitFrame(frame, false).submitted;
}

CanTxResult BspCan::sendLatestFrame(const CanFrame& frame)
{
    return submitFrame(frame, true);
}

CanTxResult BspCan::submitFrame(const CanFrame& frame, bool latest_only)
{
    const bool args_valid =
        hcan_ != nullptr && hcan_->Instance != nullptr && !frame.is_extended &&
        isValidStdId(frame.id) && frame.dlc <= 8;

    CAN_TxHeaderTypeDef tx_header{};
    if (args_valid)
    {
        tx_header.StdId = frame.id;
        tx_header.IDE = CAN_ID_STD;         // 标准帧
        tx_header.RTR = CAN_RTR_DATA;       // 数据帧
        tx_header.DLC = frame.dlc;
        tx_header.TransmitGlobalTime = DISABLE;
    }

    CanTxResult result{};
    platform::CriticalGuard guard;

    if (!args_valid || recovering_.load(std::memory_order_acquire))
    {
        ++tx_errors_;
        return result;
    }

    if (latest_only)
    {
        // 旧帧可能已完成。检查挂起状态、请求撤销和复用邮箱在同一任务临界区内执行。
        uint32_t pending = 0U;
        for (std::size_t i = 0; i < std::size(latest_tx_ids_); ++i)
        {
            const uint32_t mailbox = 1U << i;
            if (latest_tx_ids_[i] == frame.id && HAL_CAN_IsTxMessagePending(hcan_, mailbox))
            {
                pending |= mailbox;
            }
        }
        if (pending != 0U)
        {
            result.replaced_pending = true;
            if (HAL_CAN_AbortTxRequest(hcan_, pending) != HAL_OK)
            {
                ++tx_errors_;
                return result;
            }
        }
    }

    // 撤销由硬件异步执行，若仍无空邮箱则交给下一拍重试。
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan_) == 0U)
    {
        ++tx_mailbox_full_;
        return result;
    }

    uint32_t tx_mailbox = 0U;
    if (HAL_CAN_AddTxMessage(hcan_, &tx_header, frame.data, &tx_mailbox) != HAL_OK)
    {
        ++tx_errors_;
        return result;
    }
    // HAL 成功时返回 CAN_TX_MAILBOX0/1/2 中的单个位掩码。
    latest_tx_ids_[std::countr_zero(tx_mailbox)] = latest_only ? frame.id : UNTRACKED;
    result.submitted = true;
    return result;
}

std::size_t BspCan::findRouteIndex(uint32_t std_id) const
{
    for (std::size_t i = 0; i < route_count_; ++i)
    {
        if (route_ids_[i] == std_id)
        {
            return i;
        }
    }
    return route_count_;
}

bool BspCan::subscribe(uint32_t std_id, RxCallback callback, void* context)
{
    if ((hcan_ != &hcan1 && hcan_ != &hcan2) ||
        !isValidStdId(std_id) ||
        callback == nullptr)
    {
        return false;
    }

    platform::IrqGuard guard;
    // 每个标准 ID 仅允许被一个设备独占订阅，重复申请直接失败暴露配置冲突。
    if (findRouteIndex(std_id) < route_count_)
    {
        return false;
    }
    if (route_count_ >= MAX_RX_ROUTES)
    {
        return false;
    }

    route_ids_[route_count_] = std_id;
    route_targets_[route_count_] = {callback, context};
    ++route_count_;
    return true;
}

bool BspCan::isBusOff() const
{
    if (hcan_ == nullptr || hcan_->Instance == nullptr)
    {
        return false;
    }
    return (hcan_->Instance->ESR & CAN_ESR_BOFF) != 0U;
}

bool BspCan::recoverIfBusOff()
{
    if (hcan_ == nullptr || hcan_->Instance == nullptr)
    {
        return false;
    }
    if (!isBusOff())
    {
        return true;
    }
    if (recovering_.exchange(true, std::memory_order_acq_rel))
    {
        return false;
    }

    // 仅通过 HAL 公开接口完成 INRQ=1 -> INRQ=0 恢复流程（不进入临界区，确保 TIM6 时基正常）。
    // 注：最佳方案是在 CubeMX 中同时启用硬件 AutoBusOff = ENABLE。
    constexpr uint32_t RX0_NOTIFICATIONS =
        CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN;
    const bool ready = (HAL_CAN_GetState(hcan_) == HAL_CAN_STATE_LISTENING)
        ? (HAL_CAN_Stop(hcan_) == HAL_OK)
        : (HAL_CAN_Init(hcan_) == HAL_OK);

    const bool started = ready &&
                         HAL_CAN_Start(hcan_) == HAL_OK &&
                         HAL_CAN_ActivateNotification(hcan_, RX0_NOTIFICATIONS) == HAL_OK;

    if (started)
    {
        platform::IrqGuard guard;
        for (auto& id : latest_tx_ids_)
        {
            id = UNTRACKED;
        }
        ++bus_off_recoveries_;
    }

    recovering_.store(false, std::memory_order_release);
    return started;
}

BspCan::Stats BspCan::stats() const
{
    platform::IrqGuard guard;
    return Stats{
        .rx_frames = rx_frames_,
        .rx_unmatched = rx_unmatched_,
        .rx_fifo_overruns = rx_fifo_overruns_,
        .tx_mailbox_full = tx_mailbox_full_,
        .tx_errors = tx_errors_,
        .bus_off_recoveries = bus_off_recoveries_,
        .last_hal_error = last_hal_error_,
        .bus_off = isBusOff()
    };
}

void BspCan::onRxInterrupt()
{
    // 硬件 FIFO0 深度为 3 帧；单次中断最多排空 8 帧，既减少并发进出 ISR 开销，又防止总线洪泛饿死任务。
    constexpr uint32_t MAX_FRAMES_PER_ISR = 8;

    for (uint32_t i = 0;
         i < MAX_FRAMES_PER_ISR &&
         HAL_CAN_GetRxFifoFillLevel(hcan_, CAN_RX_FIFO0) > 0U;
         ++i)
    {
        CAN_RxHeaderTypeDef header{};
        CanRxFrame rx{};

        if (HAL_CAN_GetRxMessage(
                hcan_,
                CAN_RX_FIFO0,
                &header,
                rx.frame.data) != HAL_OK)
        {
            return;
        }

        rx.received_at_ms = HAL_GetTick();

        // 当前电机使用标准数据帧。
        if (header.RTR != CAN_RTR_DATA ||
            header.IDE != CAN_ID_STD ||
            header.DLC > 8)
        {
            continue;
        }

        rx.frame.id = header.StdId;
        rx.frame.dlc = static_cast<uint8_t>(header.DLC);
        rx.frame.is_extended = false;
        ++rx_frames_;

        const std::size_t idx = findRouteIndex(rx.frame.id);
        if (idx < route_count_)
        {
            const auto& target = route_targets_[idx];
            target.callback(target.context, rx);
        }
        else
        {
            ++rx_unmatched_;
        }
    }
}

void BspCan::onErrorInterrupt()
{
    if (hcan_ == nullptr)
    {
        return;
    }

    const uint32_t error = HAL_CAN_GetError(hcan_);
    last_hal_error_ = error;
    if ((error & HAL_CAN_ERROR_RX_FOV0) != 0U)
    {
        ++rx_fifo_overruns_;
    }
    (void)HAL_CAN_ResetError(hcan_);
}

BspCan& can1()
{
    return can1_instance;
}

BspCan& can2()
{
    return can2_instance;
}

// 重写 HAL 库的 RX FIFO0 中断回调函数
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan == &hcan1) {
        can1().onRxInterrupt();
    }
    if (hcan == &hcan2) {
        can2().onRxInterrupt();
    }
}

// 重写 HAL 库的 CAN 错误回调函数（含 FIFO0 溢出）
extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan == &hcan1) {
        can1().onErrorInterrupt();
    }
    if (hcan == &hcan2) {
        can2().onErrorInterrupt();
    }
}
