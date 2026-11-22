#include "bench/Runtime.h"
#include "bench/ForceControl.h"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <pthread.h>
#include <sys/mman.h>
#include <time.h>

namespace bench {
std::uint64_t monotonicNs() noexcept {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return std::uint64_t(t.tv_sec) * 1000000000ULL + t.tv_nsec;
}
motion::Result UnavailableForceLaw::activate(const motion::InitialCommandState &) noexcept {
    return motion::Result::err(motion::Status::Unsupported, "力反馈控制律尚未实现");
}
motion::Result UnavailableForceLaw::step(const motion::CycleContext &, const ForceBalanceInput &,
                                         motion::VelocityIntent &out) noexcept {
    out = {};
    return motion::Result::err(motion::Status::NotActive, "力反馈控制律未激活");
}
bool Runtime::receipt(const Message &request, Code result) noexcept {
    Message m;
    m.op = Op::Reply;
    m.session = session_;
    m.generation = snap_.generation;
    m.sequence = request.sequence;
    m.stampNs = snap_.now;
    m.progress = snap_.cycle;
    m.a = std::uint64_t(result);
    m.b = std::uint64_t(safety_.state());
    m.c = bits(snap_.position);
    m.d = bits(snap_.velocity);
    m.e = snap_.cycle;
    return shared_.receipts.push(m);
}
void Runtime::stop(Code reason) noexcept {
    if (safety_.state() != State::Stopping && safety_.state() != State::FaultLatched)
        stopSince_ = snap_.now;
    if (safety_.state() != State::Stopping && safety_.state() != State::FaultLatched)
        shared_.cancellationEpoch.fetch_add(1, std::memory_order_acq_rel);
    safety_.stop(reason);
}
void Runtime::advance(double dt, std::uint64_t now) noexcept {
    if (safety_.state() == State::Running) {
        const auto p = motion::sampleTrajectory(
            segment_, motion::DurationNs{static_cast<std::int64_t>(now - startNs_)});
        if (!std::isfinite(p.q.v) || !std::isfinite(p.v.v) ||
            p.q.v < settings_.limits.qMin.v - 1e-12 || p.q.v > settings_.limits.qMax.v + 1e-12) {
            stop(Code::InvalidInput);
            return;
        }
        snap_.position = p.q.v;
        snap_.velocity = p.v.v;
        if (p.ended) {
            safety_.stop(Code::Ok);
            snap_.velocity = 0;
            safety_.stopped();
            if (activeCommand_) {
                receipt(active_, Code::ReferenceFinished);
                activeCommand_ = false;
            }
        }
    } else if (safety_.state() == State::Stopping) {
        // 明确只用于fake模型的减速，不冒充真实驱动安全停止或限jerk方案。
        const double old = snap_.velocity;
        const double change = settings_.limits.amax.v * dt;
        snap_.velocity = (old > 0) ? std::max(0.0, old - change) : std::min(0.0, old + change);
        snap_.position += (old + snap_.velocity) * 0.5 * dt;
        if (snap_.position < settings_.limits.qMin.v || snap_.position > settings_.limits.qMax.v) {
            snap_.position =
                std::clamp(snap_.position, settings_.limits.qMin.v, settings_.limits.qMax.v);
            snap_.velocity = 0;
        }
        if (snap_.velocity == 0) {
            safety_.stopped();
            if (activeCommand_) {
                receipt(active_, safety_.reason() == Code::Ok ? Code::Stopped : safety_.reason());
                activeCommand_ = false;
            }
        }
        // fake能够确认自己的模型速度；真实反馈无效时绝不可照抄此判据。
        if (now - stopSince_ > settings_.stopTimeoutNs && snap_.velocity != 0) {
            snap_.velocity = 0;
            safety_.stop(Code::Fault);
            safety_.stopped();
        }
    }
}
void Runtime::cycle(std::uint64_t now, std::uint64_t lateness) noexcept {
    snap_.now = now;
    ++snap_.cycle;
    snap_.maxLateNs = std::max(snap_.maxLateNs, lateness);
    const double dt =
        previousNs_ ? std::min(double(now - previousNs_) * 1e-9, double(settings_.periodNs) * 2e-9)
                    : double(settings_.periodNs) * 1e-9;
    previousNs_ = now;
    const auto generation = shared_.generation.load(std::memory_order_acquire);
    if (generation != snap_.generation) {
        if (snap_.generation != 0)
            stop(Code::Disconnected);
        safety_.revoke();
        snap_.generation = generation;
    }
    Renewal renewal{};
    for (unsigned i = 0; i < 8 && shared_.renewals.pop(renewal); ++i)
        if (renewal.generation == generation && renewal.deadline > now &&
            renewal.deadline - now <= settings_.leaseNs)
            safety_.renew(renewal.deadline);
    const auto stopCode = shared_.stop.request.exchange(0, std::memory_order_acq_rel);
    if (stopCode)
        stop(Code(stopCode));
    if (lateness > settings_.maxLatenessNs)
        stop(Code::Timing);
    const auto beforeTick = safety_.state();
    safety_.tick(now, true);
    if (beforeTick != State::Stopping && safety_.state() == State::Stopping) {
        stopSince_ = now;
        shared_.cancellationEpoch.fetch_add(1, std::memory_order_acq_rel);
    }
    // 终态队列容量预留：每拍最多处理4条命令，消费者阻塞时不继续准入。
    Command cmd{};
    for (unsigned i = 0; i < 4; ++i) {
        if (pendingGeneration_ || shared_.receipts.producerFree() < 4) {
            stop(Code::QueueFull);
            break;
        }
        if (!shared_.commands.pop(cmd))
            break;
        const auto &m = cmd.message;
        Code code = Code::Ok;
        if (m.session != session_ || m.generation != generation)
            code = Code::Session;
        else if (cmd.cancellationEpoch != shared_.cancellationEpoch.load(std::memory_order_acquire))
            code = Code::Expired;
        else if (m.stampNs > now || now - m.stampNs >= settings_.leaseNs)
            code = Code::Expired;
        else if (m.op == Op::Reset) {
            if (!safety_.reset(now, snap_.velocity == 0))
                code = Code::Fault;
        } else if (m.op == Op::Move) {
            if (!safety_.canMove(now))
                code = Code::NoLease;
            else if (!cmd.segment.valid ||
                     std::abs(cmd.segment.start.q.v - snap_.position) > 1e-10 ||
                     snap_.velocity != 0)
                code = Code::Busy;
            else {
                segment_ = cmd.segment;
                startNs_ = now;
                active_ = m;
                activeCommand_ = true;
                safety_.started();
            }
        } else
            code = Code::Invalid;
        if (!receipt(m, code)) {
            pendingGeneration_ = 1;
            stop(Code::QueueFull);
        }
    }
    advance(dt, now);
    snap_.state = safety_.state();
    snap_.reason = safety_.reason();
    // 标识为合成原始量；不产生N，也不冒充真实采样或物理同时采样。
    snap_.raw0 = 1000 + double(snap_.cycle % 100);
    snap_.raw1 = 2000 + double(snap_.cycle % 100);
    if (!shared_.snapshots.push(snap_))
        ++snap_.droppedTelemetry;
}
void Runtime::run(bool requireRealtime) noexcept {
    // Linux服务线程独立调度。fake默认不申请实时权限，避免虚报实时验证。
    volatile unsigned char preTouch[32768]{};
    for (std::size_t i = 0; i < sizeof(preTouch); i += 4096)
        preTouch[i] = 0;
    if (requireRealtime) {
        sched_param p{};
        p.sched_priority = settings_.realtimePriority;
        if (p.sched_priority < 1 || p.sched_priority > 99) {
            shared_.startupFailed.store(true, std::memory_order_release);
            return;
        }
        if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0 ||
            pthread_setschedparam(pthread_self(), SCHED_FIFO, &p) != 0) {
            shared_.startupFailed.store(true, std::memory_order_release);
            return;
        }
    }
    shared_.initialized.store(true, std::memory_order_release);
    auto next = monotonicNs() + settings_.periodNs;
    while (!shared_.quit.load(std::memory_order_acquire)) {
        timespec deadline{time_t(next / 1000000000ULL), long(next % 1000000000ULL)};
        int rc;
        do {
            rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
        } while (rc == EINTR);
        if (rc) {
            shared_.startupFailed.store(true, std::memory_order_release);
            return;
        }
        const auto now = monotonicNs();
        const auto late = now > next ? now - next : 0;
        cycle(now, late);
        // 不追赶补拍：迟到后推进至下一未来网格。
        next += settings_.periodNs;
        if (next <= now)
            next += (1 + (now - next) / settings_.periodNs) * settings_.periodNs;
    }
}
} // namespace bench
