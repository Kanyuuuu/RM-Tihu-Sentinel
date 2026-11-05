#include "./bsp_uart.hpp"
#include "usart.h"

BspUart& uart1()
{
    static BspUart Instance(&huart1);
    return Instance;
}

BspUart& uart3()
{
    static BspUart Instance(&huart3);
    return Instance;
}

BspUart& uart6()
{
    static BspUart Instance(&huart6);
    return Instance;
}
