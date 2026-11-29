#ifndef STIFFNESS_SPSC_H
#define STIFFNESS_SPSC_H

#include <atomic>
#include <cstdint>
#include <cstring>

/* 离散命令：定容 SPSC。不用最新值覆盖尚未执行的使能或停机。 */
template <typename T, int N>
struct SpscQueue {
    static_assert(N >= 2, "队列至少两格");
    T items[N]{};
    std::atomic<uint32_t> head{0};
    std::atomic<uint32_t> tail{0};

    bool push(const T& item)
    {
        uint32_t t = tail.load(std::memory_order_relaxed);
        uint32_t next = (t + 1u) % (uint32_t)N;
        if (next == head.load(std::memory_order_acquire)) return false;
        items[t] = item;
        tail.store(next, std::memory_order_release);
        return true;
    }

    bool pop(T& out)
    {
        uint32_t h = head.load(std::memory_order_relaxed);
        if (h == tail.load(std::memory_order_acquire)) return false;
        out = items[h];
        head.store((h + 1u) % (uint32_t)N, std::memory_order_release);
        return true;
    }

    uint32_t size_approx() const
    {
        uint32_t h = head.load(std::memory_order_acquire);
        uint32_t t = tail.load(std::memory_order_acquire);
        return (t + (uint32_t)N - h) % (uint32_t)N;
    }
};

/* 连续量三槽。槽状态互斥：先 CAS 占有，再读写数据。写者不等待读者。 */
template <typename T>
struct TripleBuffer {
    enum State { FREE = 0, WRITING = 1, READY = 2, READING = 3 };
    T items[3]{};
    std::atomic<int> state[3]{};

    void publish(const T& item)
    {
        for (;;) {
            int w = claim_free();
            if (w < 0) w = claim_ready();
            if (w < 0) continue;
            items[w] = item;
            for (int i = 0; i < 3; ++i) {
                if (i == w) continue;
                int expected = READY;
                state[i].compare_exchange_strong(expected, FREE, std::memory_order_acq_rel);
            }
            state[w].store(READY, std::memory_order_release);
            return;
        }
    }

    bool load(T& out)
    {
        for (int n = 0; n < 8; ++n) {
            for (int i = 0; i < 3; ++i) {
                int expected = READY;
                if (!state[i].compare_exchange_strong(expected, READING, std::memory_order_acq_rel)) continue;
                out = items[i];
                state[i].store(FREE, std::memory_order_release);
                return true;
            }
        }
        return false;
    }

private:
    int claim_free()
    {
        for (int i = 0; i < 3; ++i) {
            int expected = FREE;
            if (state[i].compare_exchange_strong(expected, WRITING, std::memory_order_acq_rel)) return i;
        }
        return -1;
    }

    int claim_ready()
    {
        for (int i = 0; i < 3; ++i) {
            int expected = READY;
            if (state[i].compare_exchange_strong(expected, WRITING, std::memory_order_acq_rel)) return i;
        }
        return -1;
    }
};

#endif
