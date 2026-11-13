#include "./bsp_can.hpp"
#include "can.h"

void BspCan::init_filter()
{
    // 开启中断前完成两个对象及 mailbox 的构造。
    (void)can1();
    (void)can2();
    
    CAN_FilterTypeDef can_filter_st{};

    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;

    can_filter_st.SlaveStartFilterBank = 14;
    
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    can_filter_st.FilterBank = 14;

    HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);   
}

// 构造函数的实现
BspCan::BspCan(CAN_HandleTypeDef* hcan) : hcan_(hcan) 
{
}

bool BspCan::sendFrame(const CanFrame& frame, uint32_t timeout){
    CAN_TxHeaderTypeDef tx_header{};
    uint32_t tx_mailbox;

    tx_header.StdId = frame.id;            // M3508/C620 规定的 1~4 号控制 ID
    tx_header.IDE = CAN_ID_STD;         // 标准帧
    tx_header.RTR = CAN_RTR_DATA;       // 数据帧
    tx_header.DLC = frame.dlc;                  // 数据长度为 8 字节
    tx_header.TransmitGlobalTime = DISABLE; 
    
    // 检查是否满
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan_) == 0) {
        return false; 
    }

    // 强行转换 const，因为 HAL 的 C 语言底层没有写好 const
    if (HAL_CAN_AddTxMessage(hcan_, &tx_header, const_cast<uint8_t*>(frame.data), &tx_mailbox) != HAL_OK) {
        return false;
    }

    return true;
}

CanRxSlot* BspCan::mailbox(uint32_t feedback_id)
{
    if (hcan_ == &hcan1)
    {
        // CAN1：按当前底盘配置。
        switch (feedback_id)
        {
        case 0x201: return &mailboxes_[0];
        case 0x202: return &mailboxes_[1];
        case 0x203: return &mailboxes_[2];
        case 0x204: return &mailboxes_[3];

        case 0x205: return &mailboxes_[4];
        case 0x206: return &mailboxes_[5];
        case 0x207: return &mailboxes_[6];
        case 0x208: return &mailboxes_[7];

        default: return nullptr;
        }
    }

    if (hcan_ == &hcan2)
    {
        // CAN2：先预留同样的 8 个 ID，后续按实际设备修改。
        // 这里访问的是 CAN2 对象自己的 mailboxes_。
        switch (feedback_id)
        {
        case 0x201: return &mailboxes_[0];
        case 0x202: return &mailboxes_[1];
        case 0x203: return &mailboxes_[2];
        case 0x204: return &mailboxes_[3];

        case 0x205: return &mailboxes_[4];
        case 0x206: return &mailboxes_[5];
        case 0x207: return &mailboxes_[6];
        case 0x208: return &mailboxes_[7];

        default: return nullptr;
        }
    }

    return nullptr;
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

    CanRxSlot* target = mailbox(rx.frame.id);

    if (target != nullptr)
    {
        target->enqueueFromISR(rx);
    }
}


BspCan& can1()
{
    static BspCan Instance(&hcan1);
    return Instance;
}

BspCan& can2()
{
    static BspCan Instance(&hcan2);
    return Instance;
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
    // 保存原中断屏蔽状态，不能退出时无条件开启中断。
    const uint32_t saved_primask = __get_PRIMASK();
    __disable_irq();

    if (count_ == 0)
    {
        __set_PRIMASK(saved_primask);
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

    __set_PRIMASK(saved_primask);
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
