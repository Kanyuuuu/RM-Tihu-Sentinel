#include "main.h"
#include "App.h"
#include "stdio.h"
#include "usart.h"
#include "User/BSP/motor_can.hpp"
#include "User/BSP/bsp_uart.hpp"
#include "User/BSP/bsp_can.hpp"


extern "C"
{
void showMotorStatus();
void dr16_rx_cb_handler(uint8_t* rx_buffer);
uint8_t rx_data[50];
}

void setup()
{
    BspCan::init_filter();
}
// void loop()
// {
//     HAL_UART_Receive(&huart3, (uint8_t*)rx_data, 18, HAL_MAX_DELAY);
//     dr16_rx_cb_handler(rx_data);
// }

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

