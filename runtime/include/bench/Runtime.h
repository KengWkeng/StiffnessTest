#pragma once
#include "bench/Safety.h"
#include "bench/SpscQueue.h"
#include "motion/planner.h"
#include <atomic>

namespace bench {
static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
              "RT transport requires lock-free 64-bit atomics on the target");
std::uint64_t monotonicNs() noexcept;
struct Settings {
    std::uint64_t periodNs = 2000000, leaseNs = 600000000, stopTimeoutNs = 1000000000,
                  maxLatenessNs = 100000000;
    motion::PlannerKind planner = motion::PlannerKind::SCurve;
    motion::TrajectoryLimits limits{{0.01}, {0.02}, {0.2}, {-0.01}, {0.01}};
    double initialPosition = 0;
    bool realtimeRequired = false;
    int realtimePriority = 0;
};
struct Command {
    Message message;
    motion::TrajectorySegment segment;
    std::uint64_t cancellationEpoch = 0;
};
struct Renewal {
    std::uint64_t generation = 0, deadline = 0;
};
struct Snapshot {
    std::uint64_t cycle = 0, now = 0, generation = 0, maxLateNs = 0, droppedTelemetry = 0;
    State state = State::Ready;
    Code reason = Code::Ok;
    double position = 0, velocity = 0, raw0 = 0, raw1 = 0;
    bool fake = true, hardwareFeedbackValid = false;
};
struct Shared {
    SpscQueue<Command, 16> commands;
    SpscQueue<Renewal, 8> renewals;
    SpscQueue<Message, 64> receipts;
    SpscQueue<Snapshot, 32> snapshots;
    StopLatch stop;
    std::atomic<std::uint64_t> generation{0};
    std::atomic<std::uint64_t> cancellationEpoch{0};
    std::atomic<bool> quit{false}, initialized{false}, startupFailed{false};
};
class Runtime {
  public:
    Runtime(Settings settings, Shared &shared, std::uint64_t session)
        : settings_(settings), shared_(shared), session_(session) {
        snap_.position = settings.initialPosition;
    }
    // 确定性测试入口，与服务周期调用同一个owner逻辑。
    void cycle(std::uint64_t now, std::uint64_t lateness = 0) noexcept;
    void run(bool requireRealtime) noexcept;
    Snapshot snapshot() const noexcept {
        return snap_;
    } // 只能owner或停机后调用
  private:
    bool receipt(const Message &, Code) noexcept;
    void stop(Code) noexcept;
    void advance(double dt, std::uint64_t now) noexcept;
    Settings settings_;
    Shared &shared_;
    std::uint64_t session_;
    RuntimeSafetyManager safety_;
    Snapshot snap_{};
    motion::TrajectorySegment segment_{};
    Message active_{};
    std::uint64_t startNs_ = 0, previousNs_ = 0, stopSince_ = 0;
    std::uint64_t pendingGeneration_ = 0;
    bool activeCommand_ = false;
};
} // namespace bench
