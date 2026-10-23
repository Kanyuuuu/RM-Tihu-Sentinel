#include "main.h"
#include "App.h"
#include "usart.h"
#include "User/BSP/motor_can.hpp"
#include "User/BSP/bsp_uart.hpp"

#include "User/Device/GM6020.hpp"

#include <cstdint>
#include <stdio.h>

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
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart3)
    {

    }
}

