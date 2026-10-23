#include "User/BSP/motor_can.hpp"
#include "can.h"
#include "gpio.h"
#include <cstdint>
#include <stdio.h>
#include "usart.h"

CANMotorGroup motor_group(&hcan1);

void CANMotorGroup::initCANFilter(void* hcan)
{
    CAN_HandleTypeDef* my_hcan = static_cast<CAN_HandleTypeDef*>(hcan);
    
    CAN_FilterTypeDef can_filter_st;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    
    HAL_CAN_ConfigFilter(my_hcan, &can_filter_st);
    HAL_CAN_Start(my_hcan);
    HAL_CAN_ActivateNotification(my_hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void CANMotorGroup::sendControlFrames() {
    // 1. 局部强转拿到句柄
    CAN_HandleTypeDef* my_hcan = static_cast<CAN_HandleTypeDef*>(this->hcan_);

    CAN_TxHeaderTypeDef tx_header;
    uint32_t tx_mailbox;
    uint8_t tx_data[8];
    
    // ==========================================
    // 发送 1~4 号电机的控制指令 (标识符为 0x200)
    // ==========================================
    
    // 填写“信封”信息
    tx_header.StdId = 0x200;            // M3508/C620 规定的 1~4 号控制 ID
    tx_header.IDE = CAN_ID_STD;         // 标准帧
    tx_header.RTR = CAN_RTR_DATA;       // 数据帧
    tx_header.DLC = 8;                  // 数据长度为 8 字节
    tx_header.TransmitGlobalTime = DISABLE; 
    
    // 调用我们写的类方法，把电流值打包到 tx_data 数组里
    this->packTxFrame_1_4(tx_data);


    // 【进阶避坑】发送前，检查一下 3 个硬件邮箱还有没有空位
    // 如果不检查，当总线拥堵时强行塞数据，会导致 HAL 库报错 (HAL_BUSY)
    if (HAL_CAN_GetTxMailboxesFreeLevel(my_hcan) > 0) {
        
        // 把信封和数据扔进邮箱，tx_mailbox 会返回被使用的邮箱号
        HAL_CAN_AddTxMessage(my_hcan, &tx_header, tx_data, &tx_mailbox);
    }
    printf("awailable mailbox: %d\n", HAL_CAN_GetTxMailboxesFreeLevel(my_hcan));
    // ==========================================
    // (可选) 如果你还挂了 5~8 号电机，同理发送 (标识符为 0x1FF)
    // ==========================================
    /*
    tx_header.StdId = 0x1FF;
    this->packTxFrame_5_8(tx_data);
    if (HAL_CAN_GetTxMailboxesFreeLevel(my_hcan) > 0) {
        HAL_CAN_AddTxMessage(my_hcan, &tx_header, tx_data, &tx_mailbox);
    }
    */
}

extern "C"
{
    void initCANFilter()
    {
        CANMotorGroup::initCANFilter(&hcan1);
    }
    void showMotorStatus()
    {
        motor_group.getMotor(3).setTargetCurrent(500);
        motor_group.sendControlFrames();
        // printf("\nangle = %d,\n"
        //     "rpm %d,\n"
        //     "target_current = %d,\n"
        //     "actual_current = %f,\n"
        //     "temperature = %d,\n"
        //     "err_code = %d\n",
        //     (int16_t)motor_group.getMotor(3).getAngleDegrees(),
        //     motor_group.getMotor(3).getSpeedRpm(),
        //     motor_group.getMotor(3).getTargetCurrent(),
        //     motor_group.getMotor(3).getActualCurrentAmps(),
        //     motor_group.getMotor(3).getTemperature(),
        //     motor_group.getMotor(3).getErrorCode());
        //     printf("DMA RX State: %d\r\n", HAL_DMA_GetState(huart3.hdmarx));
    }
    
}

// 2. 重写 HAL 库的 RX FIFO0 中断回调函数
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    // 为了防止多个 CAN 外设冲突，先判断一下是不是我们配置的 CAN1
    if (hcan->Instance == CAN1) 
    {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];

        // 关键步骤：从 FIFO0 中取出数据，这会自动清除硬件的中断标志位
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            // 确保是标准帧数据
            if (rx_header.IDE == CAN_ID_STD)
            {
                // 将取出的 CAN ID 和 数据负载 传给你的 C++ 处理函数
                motor_group.handleRxInterrupt(rx_header.StdId, rx_data);
            }
        }
    }
}



