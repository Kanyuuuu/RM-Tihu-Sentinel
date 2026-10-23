#include "./bsp_can.hpp"
#include "can.h"

void BspCan::init_filter()
{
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

bool BspCan::recvFrame(CanFrame& frame){
    const uint32_t tail = tail_.load();

    if (tail == head_.load()) {
        return false;  // 队列空。
    }

    frame = rx_buffer_[tail];           // 先取出数据。
    tail_.store((tail + 1) % RX_SIZE);   // 再更新读位置。

    return true;
}

void BspCan::onRxInterrupt()
{
    CAN_RxHeaderTypeDef header{};
    CanFrame frame;

    // 从硬件取出一帧。
    if (HAL_CAN_GetRxMessage(
            hcan_, CAN_RX_FIFO0, &header, frame.data) != HAL_OK) {
        return;
    }

    if (header.RTR != CAN_RTR_DATA || header.DLC > 8) {
        return;
    }

    frame.is_extended = (header.IDE == CAN_ID_EXT);
    frame.id = frame.is_extended ? header.ExtId : header.StdId;
    frame.dlc = header.DLC;

    const uint32_t head = head_.load();
    const uint32_t next = (head + 1) % RX_SIZE;

    if (next == tail_.load()) {
        return;  // 队列满，丢弃这帧。
    }

    rx_buffer_[head] = frame;  // 先写数据。
    head_.store(next);         // 再更新写位置。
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

