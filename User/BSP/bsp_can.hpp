#pragma once

#include <atomic>
#include <cstdint>

#include "stm32f4xx_hal.h"
#include "User/BSP/can_bus.hpp"

class BspCan : public ICanBus
{
public:
    enum class StartResult : uint8_t
    {
        Ok, Can1FilterFailed, Can2FilterFailed, Can1StartFailed, Can2StartFailed,
        Can1RxNotificationFailed, Can2RxNotificationFailed
    };

    // CAN 总线运行统计与健康快照，供安全监控和调试观测使用。
    struct Stats
    {
        uint32_t rx_frames = 0;           // 收到有效标准数据帧次数
        uint32_t rx_unmatched = 0;        // 未绑定路由而被丢弃的标准帧次数
        uint32_t rx_fifo_overruns = 0;    // 硬件 RX FIFO0 溢出次数
        uint32_t tx_mailbox_full = 0;     // 发送时硬件 3 邮箱全满次数
        uint32_t tx_errors = 0;           // 参数非法、恢复中或 HAL 提交失败次数
        uint32_t bus_off_recoveries = 0;  // 软件触发 Bus-Off 恢复的次数
        uint32_t last_hal_error = 0;      // 最近一次错误回调记录的 HAL 错误码
        bool bus_off = false;             // 查询瞬间硬件 ESR.BOFF 状态
    };

    static_assert(
        std::atomic<bool>::is_always_lock_free,
        "BspCan recovery guard requires lock-free atomic<bool>"
    );

    // 在任务启动前调用一次。返回第一个失败的步骤。
    static StartResult startBuses();
    explicit BspCan(CAN_HandleTypeDef* hcan);

    // 立即尝试提交标准数据帧（内部加任务级临界区保护）；参数无效、恢复中或邮箱满时返回 false。
    bool sendFrame(const CanFrame& frame) override;

    // 非阻塞请求撤销同 ID 的过期周期帧，再尝试提交本拍给定。
    CanTxResult sendLatestFrame(const CanFrame& frame) override;

    // 显式引入基类便捷重载 subscribe(std_id, CanMailbox&)。
    using ICanBus::subscribe;

    // 按标准帧 ID 独占订阅接收回调（0x000~0x7FF）。
    // ID 无效、回调为空、已被占用或本总线路由表已满时返回 false。
    bool subscribe(uint32_t std_id, RxCallback callback, void* context) override;

    // 查询硬件当前是否处于 Bus-Off 状态。
    bool isBusOff() const;

    // 仅在任务上下文调用（禁止在临界区或中断中调用）：
    // 若硬件处于 Bus-Off，按 RM0090 流程执行 Stop -> Start 尝试恢复总线。
    // 非 Bus-Off 或恢复成功返回 true；硬件句柄无效、并发恢复中或重启失败返回 false。
    bool recoverIfBusOff();

    // 获取当前总线运行统计快照。
    Stats stats() const;

    void onRxInterrupt();
    void onErrorInterrupt();

private:
    struct RouteTarget
    {
        RxCallback callback = nullptr;
        void* context = nullptr;
    };

    // 返回匹配 std_id 的路由下标；未找到返回 route_count_。
    std::size_t findRouteIndex(uint32_t std_id) const;
    CanTxResult submitFrame(const CanFrame& frame, bool latest_only);

    CAN_HandleTypeDef* hcan_;

    // 记录各硬件邮箱最近一次提交的周期帧 ID。普通帧复用邮箱时清除标签。
    static constexpr uint32_t UNTRACKED = MAX_STD_ID + 1U;
    uint32_t latest_tx_ids_[3]{UNTRACKED, UNTRACKED, UNTRACKED};

    // ID 数组与目标数组分离存放，提升中断查表时的缓存局部性。
    uint32_t route_ids_[MAX_RX_ROUTES]{};
    RouteTarget route_targets_[MAX_RX_ROUTES]{};
    std::size_t route_count_ = 0;

    std::atomic<bool> recovering_{false};
    uint32_t rx_frames_ = 0;
    uint32_t rx_unmatched_ = 0;
    uint32_t rx_fifo_overruns_ = 0;
    uint32_t tx_mailbox_full_ = 0;
    uint32_t tx_errors_ = 0;
    uint32_t bus_off_recoveries_ = 0;
    uint32_t last_hal_error_ = 0;
};

BspCan& can1();
BspCan& can2();
