#pragma once

#include <cstddef>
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
    static constexpr std::size_t MAX_RX_SLOTS = 12;
    static constexpr uint32_t MAX_STD_ID = 0x7FFu;

    enum class StartResult : uint8_t
    {
        Ok, Can1FilterFailed, Can2FilterFailed, Can1StartFailed, Can2StartFailed,
        Can1RxNotificationFailed, Can2RxNotificationFailed
    };

    static constexpr bool isValidStdId(uint32_t id)
    {
        return id <= MAX_STD_ID;
    }

    // 在任务启动前调用一次。返回第一个失败的步骤。
    static StartResult startBuses();
    explicit BspCan(CAN_HandleTypeDef* hcan);

    // 立即尝试提交标准数据帧（内部加任务级临界区保护）；参数无效或发送邮箱满时返回 false。
    bool sendFrame(const CanFrame& frame);

    // 按标准帧 ID 打开或复用接收槽位（任意 0x000~0x7FF，不区分电机协议）。
    // 相同 ID 重复打开返回同一个邮箱，每个 ID 应只由一个设备消费。
    // ID 无效或本总线槽位已满时返回 nullptr。
    CanRxSlot* openMailbox(uint32_t std_id);

    void onRxInterrupt();

private:
    struct RxEntry
    {
        uint32_t std_id = 0;
        CanRxSlot slot{};
    };

    CanRxSlot* findMailbox(uint32_t std_id);

    CAN_HandleTypeDef* hcan_;
    RxEntry rx_entries_[MAX_RX_SLOTS]{};
    std::size_t rx_count_ = 0;
};

BspCan& can1();
BspCan& can2();
