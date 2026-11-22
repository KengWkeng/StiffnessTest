#include "EthercatCycle.h"

#include "igh_session.h"

#include <ctime>
#include <cstdio>
#include <cstring>

namespace {

void add_ns(timespec& ts, uint32_t ns)
{
    ts.tv_nsec += ns;
    while (ts.tv_nsec >= 1000000000L) {
        ts.tv_nsec -= 1000000000L;
        ts.tv_sec += 1;
    }
}

bool before(const timespec& a, const timespec& b)
{
    return a.tv_sec < b.tv_sec || (a.tv_sec == b.tv_sec && a.tv_nsec < b.tv_nsec);
}

} // namespace

EthercatCycle::EthercatCycle(QObject* parent) : QObject(parent)
{
    m_ui.setInterval(50);
    connect(&m_ui, &QTimer::timeout, this, [this]() {
        uint32_t n = m_note_pub.load(std::memory_order_acquire);
        if (n != m_note_seen) {
            emit logLine(QString::fromUtf8(m_notes[(n - 1) % 4]));
            m_note_seen = n;
        }
        emit snapshotTick();
    });
}

void EthercatCycle::setCustomLaw(CustomLaw law)
{
    if (m_run.load()) return;
    m_custom = law;
}

void EthercatCycle::pushNote(const char* text)
{
    if (!text) return;
    uint32_t n = m_note_pub.load(std::memory_order_relaxed);
    std::snprintf(m_notes[n % 4], sizeof m_notes[0], "%s", text);
    m_note_pub.store(n + 1, std::memory_order_release);
}

EthercatCycle::~EthercatCycle()
{
    stopJoin();
}

bool EthercatCycle::start(const AppJson& cfg)
{
    if (m_thread.joinable()) return false;
    m_cfg = cfg;
    m_run.store(true);
    m_epoch.store(1);
    m_thread = std::thread([this]() { threadMain(); });
    m_ui.start();
    return true;
}

void EthercatCycle::stopJoin()
{
    m_run.store(false);
    if (m_thread.joinable()) m_thread.join();
    m_ui.stop();
}

bool EthercatCycle::submit(const MotionCmd& cmd)
{
    MotionCmd c = cmd;
    c.epoch = m_epoch.load();
    c.seq = m_seq.fetch_add(1u);
    if (c.deadline_ns == 0) {
        timespec ts{};
        clock_gettime(CLOCK_MONOTONIC, &ts);
        c.deadline_ns = (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec + m_cfg.default_deadline_ns;
    }
    return m_cmds.push(c);
}

bool EthercatCycle::latest(BusSnapshot& out)
{
    return m_snap.load(out);
}

void EthercatCycle::publish(const BusSnapshot& s)
{
    m_snap.publish(s);
}

void EthercatCycle::threadMain()
{
    IghHooks hooks;
    hooks.log = [](void* ctx, const char* text) {
        static_cast<EthercatCycle*>(ctx)->pushNote(text);
    };
    hooks.ctx = this;
    hooks.custom = m_custom;
    hooks.run = &m_run;
    hooks.cmds = &m_cmds;
    hooks.publish = [](void* ctx, const BusSnapshot& snap) {
        static_cast<EthercatCycle*>(ctx)->publish(snap);
    };
    int rc = igh_session_main(m_cfg, hooks);
    if (rc != -2) return;

    m_sim.store(true);
    pushNote("模拟域：未链接 IgH，不是现场硬件");
    AxisRuntime runtime[2];
    for (int i = 0; i < 2; ++i) {
        if (i >= m_cfg.axes.size()) continue;
        const AxisJson& ax = m_cfg.axes[i];
        runtime[i].enabled = ax.enabled;
        runtime[i].present = ax.enabled;
        runtime[i].mode_confirmed = true;
        runtime[i].dc_ready = ax.dc.has_value();
        runtime[i].allow_motion = ax.dc.has_value();
        runtime[i].statusword = 0x0040;
        runtime[i].limits.max_speed = ax.max_speed.value_or(0);
        runtime[i].limits.max_accel = ax.max_accel.value_or(0);
        runtime[i].limits.max_jerk = ax.max_jerk.value_or(0);
        runtime[i].limits.mode = ax.trajectory;
    }
    BusSnapshot hello{};
    hello.sim = true;
    std::snprintf(hello.note, sizeof hello.note, "模拟域：未链接 IgH，不是现场硬件");
    publish(hello);

    uint32_t period = m_cfg.cycle_ns == 0 ? 1000000u : m_cfg.cycle_ns;
    timespec wakeup{};
    clock_gettime(CLOCK_MONOTONIC, &wakeup);
    while (m_run.load(std::memory_order_acquire)) {
        add_ns(wakeup, period);
        timespec now{};
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (before(wakeup, now)) {
            wakeup = now;
            add_ns(wakeup, period);
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wakeup, nullptr);
        uint64_t now_ns = (uint64_t)wakeup.tv_sec * 1000000000ull + (uint64_t)wakeup.tv_nsec;
        MotionCmd batch[8];
        int n = 0;
        while (n < 8 && m_cmds.pop(batch[n])) ++n;
        CycleStepResult step{};
        cycle_apply_cmds(runtime, batch, n, m_epoch.load(), now_ns, m_custom, step);
        for (int i = 0; i < 2; ++i) {
            if (!runtime[i].operation_requested) runtime[i].statusword = 0x0040;
            else runtime[i].statusword = 0x0027;
        }
        cycle_emit(runtime, period / 1e9, 1, m_custom, step);
        for (int i = 0; i < 2; ++i) {
            if (runtime[i].operation_requested && step.axis[i].live)
                runtime[i].actual = step.axis[i].target;
        }
        BusSnapshot snap{};
        snap.sim = true;
        snap.motion_allowed = false;
        for (int i = 0; i < 2; ++i) {
            snap.actual[i] = runtime[i].actual;
            snap.axis_enabled[i] = runtime[i].enabled;
            snap.axis_on[i] = runtime[i].present;
            snap.mode_ok[i] = runtime[i].dc_ready;
            if (runtime[i].dc_ready) snap.motion_allowed = true;
        }
        if (m_cfg.io.enabled) {
            /* 模拟域没有采样。不把多项式在 0 上的结果当成力。 */
            snap.io_on = false;
            snap.force_ok[0] = false;
            snap.force_ok[1] = false;
        }
        publish(snap);
    }
}
