#include "main.h"
#include "App.h"
#include "stdio.h"
#include "usart.h"
#include "User/BSP/motor_can.hpp"
#include "User/BSP/bsp_uart.hpp"

#include "User/Device/GM6020.hpp"
#include <cstdint>


extern "C"
{
void showMotorStatus();
void dr16_rx_cb_handler(uint8_t* rx_buffer);
uint8_t rx_data[50];
}

void setup()
{
    BspCan::init_filter();

    (void)can1();
    (void)can2();
}

static GM6020 motor4{4};
static uint16_t rpm{0};

void loop()
{
    // 接收：把帧交给电机自己判断和解析。
    CanFrame rx;

    while (can1().recvFrame(rx)) {
        motor4.onFrame(rx);
    }
    rpm = motor4.feedback().speed_rpm;


    // 发送：设置目标，打包，再交给 CAN。
    motor4.setCurrentRaw(250);

    CanFrame tx{motor4.commandId(), 8};

    if (motor4.packCommand(tx)) {
        can1().sendFrame(tx);
    }
    // HAL_UART_Receive(&huart3, (uint8_t*)rx_data, 18, HAL_MAX_DELAY);
    // dr16_rx_cb_handler(rx_data);
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  static uint16_t tick = 0;
    if (huart->Instance == USART3)
    {
      tick++;
        // DR16固定18字节，丢弃碎片帧
        if (Size == 18)
        {
            dr16_rx_cb_handler(rx_data);
            if(tick >= 1000)
            {
              tick = 0;
              HAL_GPIO_TogglePin(LED_B_GPIO_Port, LED_B_Pin);
            }
            
        }
        // 【末尾重启接收】
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_data, 50);
    }

}

