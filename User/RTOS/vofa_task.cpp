#include "cmsis_os.h"
#include "User/App/board.hpp"

extern "C" void StartVofaTask(void* argument)
{
    (void)argument;

    // 显式启动 VOFA 串口的调试命令接收。
    const bool rx_started = board::vofaUart().startReceive();
    configASSERT(rx_started);

    BspUart::RxData data{};
    uint32_t wake_tick = osKernelGetTickCount();

    for (;;)
    {
        // 非阻塞读取，每轮最多处理一个队列容量的数据块。
        for (uint16_t i = 0; i < BspUart::QUEUE_LENGTH; ++i)
        {
            const bool received = board::vofaUart().receive(data, 0);
            // 出队后、解析前检查，避免跨丢块拼接成启动命令。
            if (board::vofaUart().discardIfRxInterrupted())
            {
                board::vofa().discardUntilNewline();
                break;
            }
            if (!received)
                break;

            // 组帧和命令解析由 VOFA 模块完成。
            board::vofa().feed(data.data, data.length, data.received_at_ms);
        }
        // 尝试发送最新显示数据。
        board::vofa().trySend();

        wake_tick += pdMS_TO_TICKS(5);
        osDelayUntil(wake_tick);
    }
}
