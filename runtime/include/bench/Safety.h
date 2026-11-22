#pragma once
#include "bench/Protocol.h"
#include <atomic>
#include <cstdint>

namespace bench {
// 本类仅由RT owner调用。输入期限由控制线程校验后发布，RT独立判断。
class RuntimeSafetyManager {
  public:
    bool canMove(std::uint64_t now) const noexcept {
        return now < deadline_ && (state_ == State::Ready || state_ == State::Stopped);
    }
    void renew(std::uint64_t deadline) noexcept {
        if (deadline > deadline_)
            deadline_ = deadline;
    }
    void tick(std::uint64_t now, bool inputValid) noexcept {
        if (state_ == State::Running && !inputValid)
            stop(Code::InvalidInput);
        if ((state_ == State::Running || state_ == State::Ready) && deadline_ && now >= deadline_)
            stop(Code::LeaseExpired);
    }
    void revoke() noexcept {
        deadline_ = 0;
    }
    void started() noexcept {
        state_ = State::Running;
        reason_ = Code::Ok;
    }
    void stop(Code reason) noexcept {
        if (state_ == State::FaultLatched)
            return;
        // 已进入保护停止后，普通停止不能把故障原因降级成正常停止。
        if (state_ == State::Stopping && reason_ != Code::Ok && reason_ != Code::Stopped)
            return;
        state_ = State::Stopping;
        reason_ = reason;
    }
    void stopped() noexcept {
        if (state_ != State::Stopping)
            return;
        state_ = (reason_ == Code::Ok || reason_ == Code::Stopped) ? State::Stopped
                                                                   : State::FaultLatched;
    }
    bool reset(std::uint64_t now, bool feedbackStopped) noexcept {
        if (state_ == State::Running || state_ == State::Stopping || now >= deadline_ ||
            !feedbackStopped)
            return false;
        state_ = State::Ready;
        reason_ = Code::Ok;
        return true;
    }
    State state() const noexcept {
        return state_;
    }
    Code reason() const noexcept {
        return reason_;
    }
    std::uint64_t deadline() const noexcept {
        return deadline_;
    }

  private:
    State state_ = State::Ready;
    Code reason_ = Code::Ok;
    std::uint64_t deadline_ = 0;
};
// 明确限定单生产者，RT仅消费。停止不是硬件急停；代次由每个服务会话固定。
struct StopLatch {
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free, "RT原子必须无锁");
    std::atomic<std::uint64_t> request{0};
};
} // namespace bench
