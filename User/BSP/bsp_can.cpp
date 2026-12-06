#include "./bsp_can.hpp"
#include "can.h"
#include "User/Platform/sync.hpp"

namespace
{
// 构造时只保存句柄，不操作硬件。
// 实例在进入 main 前建立，避免在 -fno-threadsafe-statics 下出现延迟构造竞态。
BspCan can1_instance{&hcan1};
BspCan can2_instance{&hcan2};
}

BspCan::StartResult BspCan::startBuses()
{
    // 两条总线的接收邮箱都须在打开中断前构造完毕。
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

    if (HAL_CAN_ActivateNotification(first, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
        return StartResult::Can1RxNotificationFailed;
    if (HAL_CAN_ActivateNotification(second, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
        return StartResult::Can2RxNotificationFailed;

    return StartResult::Ok;
}

// 构造函数的实现
BspCan::BspCan(CAN_HandleTypeDef* hcan) : hcan_(hcan) 
{
}

bool BspCan::sendFrame(const CanFrame& frame)
{
    if (hcan_ == nullptr || frame.is_extended ||
        !isValidStdId(frame.id) || frame.dlc > 8)
    {
        return false;
    }

    CAN_TxHeaderTypeDef tx_header{};
    uint32_t tx_mailbox = 0;

    tx_header.StdId = frame.id;
    tx_header.IDE = CAN_ID_STD;         // 标准帧
    tx_header.RTR = CAN_RTR_DATA;       // 数据帧
    tx_header.DLC = frame.dlc;
    tx_header.TransmitGlobalTime = DISABLE;

    platform::CriticalGuard guard;

    // 检查是否满
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan_) == 0)
    {
        return false;
    }

    // 强行转换 const，因为 HAL 的 C 语言底层没有写好 const
    return HAL_CAN_AddTxMessage(
        hcan_,
        &tx_header,
        const_cast<uint8_t*>(frame.data),
        &tx_mailbox
    ) == HAL_OK;
}

CanRxSlot* BspCan::findMailbox(uint32_t std_id)
{
    for (std::size_t i = 0; i < rx_count_; ++i)
    {
        if (rx_entries_[i].std_id == std_id)
        {
            return &rx_entries_[i].slot;
        }
    }
    return nullptr;
}

CanRxSlot* BspCan::openMailbox(uint32_t std_id)
{
    if ((hcan_ != &hcan1 && hcan_ != &hcan2) || !isValidStdId(std_id))
    {
        return nullptr;
    }

    platform::IrqGuard guard;
    if (CanRxSlot* existing = findMailbox(std_id))
    {
        return existing;
    }
    if (rx_count_ >= MAX_RX_SLOTS)
    {
        return nullptr;
    }

    auto& entry = rx_entries_[rx_count_];
    entry.std_id = std_id;
    ++rx_count_;
    return &entry.slot;
}

void BspCan::onRxInterrupt()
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
        return;
    }

    rx.frame.id = header.StdId;
    rx.frame.dlc = static_cast<uint8_t>(header.DLC);
    rx.frame.is_extended = false;

    CanRxSlot* target = findMailbox(rx.frame.id);

    if (target != nullptr)
    {
        target->enqueueFromISR(rx);
    }
}


BspCan& can1()
{
    return can1_instance;
}

BspCan& can2()
{
    return can2_instance;
}

// 2. 重写 HAL 库的 RX FIFO0 中断回调函数
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    // 为了防止多个 CAN 外设冲突，先判断一下是不是我们配置的 CAN1
    if (hcan == &hcan1) {
        can1().onRxInterrupt();
    }
    if (hcan == &hcan2) {
        can2().onRxInterrupt();
    }
}

bool CanRxSlot::dequeue(CanRxFrame& out)
{
    platform::IrqGuard guard;

    if (count_ == 0)
    {
        return false;
    }

    // 完整复制一帧及其时间戳。
    out = buffer_[read_index_];

    ++read_index_;
    if (read_index_ == CAPACITY)
    {
        read_index_ = 0;
    }

    --count_;

    return true;
}

void CanRxSlot::enqueueFromISR(const CanRxFrame& rx)
{
    // 未满时，这里是空闲位置。
    // 已满时，write_index_ 与 read_index_ 重合，
    // 此次写入直接覆盖最旧帧。
    buffer_[write_index_] = rx;

    ++write_index_;
    if (write_index_ == CAPACITY)
    {
        write_index_ = 0;
    }

    if (count_ == CAPACITY)
    {
        // 最旧帧已被覆盖，读位置前移。
        // 元素数量仍保持 CAPACITY。
        ++read_index_;
        if (read_index_ == CAPACITY)
        {
            read_index_ = 0;
        }
    }
    else
    {
        ++count_;
    }
}
