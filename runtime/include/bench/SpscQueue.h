#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <type_traits>

namespace bench {
// 固定槽位所有权：生产者仅写未发布槽，消费者仅读已发布槽。
// release/acquire 交接槽位后才能复用；禁止第二生产者/消费者。
template <class T, std::size_t Capacity> class SpscQueue {
    static_assert(Capacity > 1, "队列容量必须大于1");
    static_assert(std::is_trivially_copyable<T>::value, "跨线程只传固定值");
    static_assert(std::atomic<std::size_t>::is_always_lock_free, "目标平台原子必须无锁");

  public:
    bool push(const T &value) noexcept {
        const auto w = write_.load(std::memory_order_relaxed);
        const auto next = (w + 1) % (Capacity + 1);
        if (next == read_.load(std::memory_order_acquire))
            return false;
        data_[w] = value;
        write_.store(next, std::memory_order_release);
        return true;
    }
    // 仅生产者查询；用于在接收新动作前预留终态容量。
    std::size_t producerFree() const noexcept {
        const auto w = write_.load(std::memory_order_relaxed);
        const auto r = read_.load(std::memory_order_acquire);
        return Capacity - ((w + Capacity + 1 - r) % (Capacity + 1));
    }
    bool pop(T &value) noexcept {
        const auto r = read_.load(std::memory_order_relaxed);
        if (r == write_.load(std::memory_order_acquire))
            return false;
        value = data_[r];
        read_.store((r + 1) % (Capacity + 1), std::memory_order_release);
        return true;
    }

  private:
    std::array<T, Capacity + 1> data_{};
    alignas(64) std::atomic<std::size_t> write_{0};
    alignas(64) std::atomic<std::size_t> read_{0};
};
} // namespace bench
