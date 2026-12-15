#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

struct CanFrame
{
    uint32_t id;
    uint8_t data[8];
    uint8_t dlc;
    bool is_extended = false;

    CanFrame(uint32_t _id = 0, uint8_t _dlc = 8) : id(_id), dlc(_dlc)
    {
        std::memset(data, 0, sizeof(data));
    }
};

// 带接收时间戳的 CAN 帧（时间戳记录中断取到该帧的时刻）。
struct CanRxFrame
{
    CanFrame frame{};
    uint32_t received_at_ms = 0;
};

struct CanTxResult
{
    bool submitted = false;         // 本帧已提交至本机邮箱，不代表对端收到。
    bool replaced_pending = false;  // 提交前发现同 ID 的上一周期帧仍挂起，撤销请求不保证拦截在途帧。
};

// 单帧最新值接收邮箱：面向电机/传感器等状态型反馈（单写入者 ISR，单读取者任务）。
// 通过奇偶版本计数 + 原子字数组实现符合 ISO C++20 内存模型的零关中断无锁读取。
class CanMailbox
{
public:
    static_assert(
        std::atomic<uint32_t>::is_always_lock_free,
        "CanMailbox requires lock-free atomic<uint32_t>"
    );
    static_assert(
        std::is_trivially_copyable_v<CanRxFrame>,
        "CanRxFrame must be trivially copyable"
    );

    static constexpr std::size_t SLOT_WORDS =
        (sizeof(CanRxFrame) + sizeof(uint32_t) - 1U) / sizeof(uint32_t);
    static constexpr uint32_t MAX_READ_ATTEMPTS = 4U;

    CanMailbox() = default;

    // 订阅后总线保存指向本对象的地址，禁止拷贝或移动。
    CanMailbox(const CanMailbox&) = delete;
    CanMailbox& operator=(const CanMailbox&) = delete;
    CanMailbox(CanMailbox&&) = delete;
    CanMailbox& operator=(CanMailbox&&) = delete;

    // 仅由所属 CAN 的接收中断（或测试桩）调用：覆盖写入最新帧。
    void writeFromISR(const CanRxFrame& rx) noexcept
    {
        uint32_t words[SLOT_WORDS]{};
        std::memcpy(words, &rx, sizeof(CanRxFrame));

        const uint32_t seq = seq_.load(std::memory_order_relaxed);
        seq_.store(seq + 1U, std::memory_order_relaxed);  // 奇数：写入进行中
        std::atomic_thread_fence(std::memory_order_release);
        for (std::size_t i = 0; i < SLOT_WORDS; ++i)
        {
            slot_words_[i].store(words[i], std::memory_order_relaxed);
        }
        seq_.store(seq + 2U, std::memory_order_release);  // 偶数：写入完成
    }

    // 仅由所属任务调用：有未读新帧时写出到 out 并返回 true；
    // 无新帧或连续被中断抢占超出上限时返回 false 且不修改 out。
    bool take(CanRxFrame& out) noexcept
    {
        for (uint32_t attempt = 0; attempt < MAX_READ_ATTEMPTS; ++attempt)
        {
            const uint32_t s1 = seq_.load(std::memory_order_acquire);
            if ((s1 & 1U) != 0U)
            {
                continue;
            }
            if (s1 == last_read_seq_)
            {
                return false;
            }

            uint32_t words[SLOT_WORDS]{};
            for (std::size_t i = 0; i < SLOT_WORDS; ++i)
            {
                words[i] = slot_words_[i].load(std::memory_order_relaxed);
            }

            std::atomic_thread_fence(std::memory_order_acquire);
            const uint32_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2)
            {
                std::memcpy(&out, words, sizeof(CanRxFrame));
                last_read_seq_ = s1;
                return true;
            }
            // 读取途中若恰好被 CAN 中断覆盖，在有界次数内重试取得最新完整帧。
        }
        return false;
    }

    // 供 ICanBus::subscribe() 注册的静态分发入口。
    static void dispatch(void* context, const CanRxFrame& rx) noexcept
    {
        static_cast<CanMailbox*>(context)->writeFromISR(rx);
    }

private:
    std::atomic<uint32_t> seq_{0};
    uint32_t last_read_seq_ = 0;
    std::atomic<uint32_t> slot_words_[SLOT_WORDS]{};
};

// 无硬件依赖的 CAN 总线最小抽象接口：只负责发帧与按标准 ID 路由派发。
class ICanBus
{
public:
    static constexpr std::size_t MAX_RX_ROUTES = 16;
    static constexpr uint32_t MAX_STD_ID = 0x7FFu;

    // 接收派发回调，运行在 CAN 接收中断上下文。
    using RxCallback = void (*)(void* context, const CanRxFrame& rx);

    static constexpr bool isValidStdId(uint32_t id)
    {
        return id <= MAX_STD_ID;
    }

    virtual bool sendFrame(const CanFrame& frame) = 0;

    // 周期给定只关心最新值。支持撤销的总线仅替换由本接口提交的同 ID 旧帧。
    virtual CanTxResult sendLatestFrame(const CanFrame& frame)
    {
        return {sendFrame(frame), false};
    }

    // 按标准帧 ID 独占订阅接收回调（0x000~0x7FF）。
    // ID 无效、回调为空、已被占用或路由表已满时返回 false。
    // context 指向的对象必须在总线运行期间持续有效。
    virtual bool subscribe(uint32_t std_id, RxCallback callback, void* context) = 0;

    // 便捷重载：绑定一个最新帧接收邮箱。
    bool subscribe(uint32_t std_id, CanMailbox& mailbox)
    {
        return subscribe(std_id, &CanMailbox::dispatch, &mailbox);
    }

protected:
    ~ICanBus() = default;
};
