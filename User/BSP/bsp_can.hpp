#pragma once

#include <cstring>
#include <cstdint>
#include "stm32f4xx_hal.h"


struct CanFrame {
    uint32_t id;
    uint8_t  data[8];
    uint8_t  dlc;
    bool     is_extended = false;

        // 构造函数
    CanFrame(uint32_t _id = 0, uint8_t _dlc = 8) : id(_id), dlc(_dlc) {
        memset(data, 0, 8);
    }
};

// FIFO 中的一个元素。
// 时间戳记录中断取到该帧的时刻。
struct CanRxFrame
{
    CanFrame frame{};
    uint32_t received_at_ms = 0;
};

// 一个设备独占的接收槽位。
class CanRxSlot
{
public:
    // 第一版为 1；以后可改为 4 等其他正整数。
    static constexpr uint32_t CAPACITY = 1;

    static_assert(
        CAPACITY > 0,
        "CAN RX FIFO capacity must be positive"
    );

    CanRxSlot() = default;

    // // 通过指针访问，不能复制出另一份接收状态。
    CanRxSlot(const CanRxSlot&) = delete;
    CanRxSlot& operator=(const CanRxSlot&) = delete;

    // 仅在所属设备的任务上下文中调用。
    // 成功取出最旧的一帧并返回 true。
    // FIFO 为空时返回 false，不修改 out。
    bool dequeue(CanRxFrame& out);

private:
    friend class BspCan;

    // 仅由所属 CAN 的接收中断调用。
    // FIFO 满时覆盖最旧帧。
    void enqueueFromISR(const CanRxFrame& rx);

    CanRxFrame buffer_[CAPACITY]{};

    uint32_t read_index_ = 0;
    uint32_t write_index_ = 0;
    uint32_t count_ = 0;
};

class BspCan
{
public:
    static void init_filter();
    explicit BspCan(CAN_HandleTypeDef* hcan);

    bool start();

    bool sendFrame(const CanFrame& frame, uint32_t timeout = 100);

    // 根据本总线上的反馈 ID，取得对应电机的 mailbox。
    // 没有配置该 ID 时返回 nullptr。
    // 每个 mailbox 只能由所属电机的控制任务消费。
    CanRxSlot* mailbox(uint32_t feedback_id);

    void onRxInterrupt();

private:
    CAN_HandleTypeDef* hcan_;

    // 每条总线各自拥有 8 个独立 mailbox。
    CanRxSlot mailboxes_[8]{};
};

BspCan& can1();
BspCan& can2();
