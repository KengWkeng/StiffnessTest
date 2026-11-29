#include "EthercatCycle.h"

#include "cia402.h"
#include "igh_session.h"
#include "linear_runtime_load.h"
#include "session_log.h"
#include <QString>

#include <ctime>
#include <cstdio>
#include <cstring>
#include <chrono>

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
        session_log_drain();
        int ph = m_phase.load();
        if (ph != m_last_emitted_phase) {
            m_last_emitted_phase = ph;
            emit phaseChanged(ph);
        }
        drainCmdResults();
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
    if (m_run.load()) return false;
    if (m_thread.joinable()) {
        /* 上一会话线程若已退出则回收，仍在跑则拒绝新会话。 */
        if (m_run.load()) return false;
        m_thread.join();
    }
    m_cfg = cfg;
    MotionCmd dump{};
    while (m_cmds.pop(dump)) {}
    CmdResult rdump{};
    while (m_results.pop(rdump)) {}
    m_qs_mask.store(0);
    m_run.store(true);
    m_sim.store(false);
    m_phase.store(IGH_PHASE_START);
    m_last_emitted_phase = -1;
    m_fail[0] = 0;
    m_epoch.fetch_add(1);
    if (m_epoch.load() == 0) m_epoch.store(1);
    session_log_line(LOG_INFO, "cycle", "-",
                     qPrintable(QString("start begin epoch=%1").arg(m_epoch.load())));
    m_thread = std::thread([this]() { threadMain(); });
    m_ui.start();
    return true;
}

void EthercatCycle::requestStop()
{
    session_log_line(LOG_INFO, "cycle", "-", "requestStop（置取消标志，不在此 join）");
    m_run.store(false);
    m_qs_mask.store(0);
    m_phase_cv.notify_all();
}

void EthercatCycle::stopJoin()
{
    session_log_line(LOG_INFO, "cycle", "-", "stopJoin begin");
    m_run.store(false);
    m_qs_mask.store(0);
    m_phase_cv.notify_all();
    if (m_thread.joinable()) m_thread.join();
    m_ui.stop();
    session_log_drain();
    if (m_phase.load() != IGH_PHASE_FAILED && m_phase.load() != IGH_PHASE_START)
        m_phase.store(IGH_PHASE_STOPPED);
    session_log_line(LOG_INFO, "cycle", "-", "stopJoin done");
}

QString EthercatCycle::lastError() const
{
    return QString::fromUtf8(m_fail);
}

int EthercatCycle::waitForPhase(int timeout_ms)
{
    const int slice = 50;
    int waited = 0;
    while (waited < timeout_ms) {
        int p = m_phase.load();
        if (p == IGH_PHASE_OPERATIONAL || p == IGH_PHASE_FAILED || p == IGH_PHASE_STOPPED)
            return p;
        std::unique_lock<std::mutex> lk(m_phase_mu);
        m_phase_cv.wait_for(lk, std::chrono::milliseconds(slice));
        waited += slice;
    }
    return m_phase.load();
}

bool EthercatCycle::submit(const MotionCmd& cmd, uint32_t* seq_out)
{
    MotionCmd c = cmd;
    c.epoch = m_epoch.load();
    c.seq = m_seq.fetch_add(1u);
    if (seq_out) *seq_out = c.seq;
    if (c.deadline_ns == 0 && c.type != CMD_QUICKSTOP && c.type != CMD_DISABLE && c.type != CMD_CLEAR_QUICKSTOP) {
        timespec ts{};
        clock_gettime(CLOCK_MONOTONIC, &ts);
        c.deadline_ns = (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec + m_cfg.default_deadline_ns;
    } else if (c.type == CMD_QUICKSTOP || c.type == CMD_DISABLE) {
        c.deadline_ns = 0;
    }
    return m_cmds.push(c);
}

void EthercatCycle::pushCmdResults(const CmdResult* r, int n)
{
    if (!r) return;
    for (int i = 0; i < n; ++i)
        m_results.push(r[i]);
}

void EthercatCycle::drainCmdResults()
{
    CmdResult r{};
    while (m_results.pop(r))
        emit commandResult(r.seq, r.type, (uint8_t)r.ack, r.reason, r.axis_mask);
}

bool EthercatCycle::requestQuickStop(uint8_t axis_mask)
{
    m_qs_mask.fetch_or(axis_mask);
    MotionCmd cmd{};
    cmd.type = CMD_QUICKSTOP;
    cmd.axis_mask = axis_mask;
    cmd.deadline_ns = 0;
    submit(cmd); /* 队列满时仍靠 qs_mask 送达 */
    return true;
}

void EthercatCycle::flushMotionQueue()
{
    MotionCmd c{};
    while (m_cmds.pop(c)) {}
}

bool EthercatCycle::latest(BusSnapshot& out)
{
    return m_snap.load(out);
}

void EthercatCycle::publish(const BusSnapshot& s)
{
    m_snap.publish(s);
}

void EthercatCycle::fillSnap(BusSnapshot& snap, AxisRuntime runtime[2], LinearRuntime* linear, bool sim)
{
    snap.sim = sim;
    snap.epoch = m_epoch.load();
    snap.motion_allowed = false;
    snap.all_slaves_op = sim; /* 模拟域无真实 AL，视为已就绪 */
    for (int i = 0; i < 2; ++i) {
        snap.actual[i] = runtime[i].actual;
        snap.target[i] = runtime[i].desired_goal;
        snap.zero[i] = runtime[i].zero;
        snap.have_zero[i] = runtime[i].have_zero;
        snap.move_seq[i] = runtime[i].move_seq;
        snap.zero_seq[i] = runtime[i].zero_seq;
        snap.statusword[i] = runtime[i].statusword;
        snap.cia_state[i] = (uint8_t)cia402_state_from_statusword(runtime[i].statusword);
        snap.axis_enabled[i] = runtime[i].enabled;
        snap.axis_on[i] = runtime[i].present;
        snap.mode_ok[i] = runtime[i].mode_confirmed;
        snap.operation_enabled[i] = cia402_state_from_statusword(runtime[i].statusword) == CIA402_OPERATION_ENABLED;
        snap.qs_latched[i] = runtime[i].qs_latched;
        {
            auto view = cia402_decode_statusword(runtime[i].statusword);
            snap.qs_active[i] = view.quick_stop_active;
            snap.fault[i] = view.fault || view.fault_reaction;
            snap.operation_enabled[i] = view.operation_enabled;
            snap.cia_state[i] = (uint8_t)view.state;
        }
        snap.pdo_valid[i] = runtime[i].enabled && runtime[i].present;
        snap.at_target[i] = axis_target_reached(runtime[i], 5);
        snap.running[i] = snap.operation_enabled[i] && !snap.at_target[i] && runtime[i].move_outstanding;
        if (runtime[i].allow_motion && runtime[i].mode_confirmed && runtime[i].dc_ready)
            snap.motion_allowed = true;
    }
    if (linear)
        linear_fill_snap(snap, *linear, nullptr);
}

void EthercatCycle::threadMain()
{
    IghHooks hooks{};
    hooks.log = [](void* ctx, const char* text) {
        static_cast<EthercatCycle*>(ctx)->pushNote(text);
    };
    hooks.ctx = this;
    hooks.custom = m_custom;
    hooks.run = &m_run;
    hooks.phase = &m_phase;
    hooks.fail_reason = m_fail;
    hooks.fail_reason_n = (int)sizeof m_fail;
    hooks.cmds = &m_cmds;
    hooks.epoch = m_epoch.load();
    hooks.qs_mask = &m_qs_mask;
    hooks.publish = [](void* ctx, const BusSnapshot& snap) {
        static_cast<EthercatCycle*>(ctx)->publish(snap);
    };
    hooks.push_results = [](void* ctx, const CmdResult* r, int n) {
        static_cast<EthercatCycle*>(ctx)->pushCmdResults(r, n);
    };
    int rc = igh_session_main(m_cfg, hooks);
    if (rc != -2) {
        std::lock_guard<std::mutex> lk(m_phase_mu);
        if (rc == 0 || rc == 3) {
            if (m_phase.load() != IGH_PHASE_FAILED)
                m_phase.store(IGH_PHASE_STOPPED);
        } else if (m_phase.load() != IGH_PHASE_FAILED) {
            m_phase.store(IGH_PHASE_FAILED);
        }
        m_run.store(false);
        m_phase_cv.notify_all();
        session_log_line(LOG_INFO, "cycle", "-",
                         rc == 3 ? "session cancelled, thread exit" :
                         (rc == 0 ? "session stopped, thread exit" : "session failed, thread exit"));
        return;
    }

    m_sim.store(true);
    {
        std::lock_guard<std::mutex> lk(m_phase_mu);
        m_phase.store(IGH_PHASE_OPERATIONAL);
        m_phase_cv.notify_all();
    }
    pushNote("模拟域：未链接 IgH，不是现场硬件");
    AxisRuntime runtime[2];
    for (int i = 0; i < 2; ++i) {
        if (i >= m_cfg.axes.size()) continue;
        const AxisJson& ax = m_cfg.axes[i];
        runtime[i].enabled = ax.enabled;
        runtime[i].present = ax.enabled;
        runtime[i].mode_confirmed = true;
        runtime[i].dc_ready = ax.dc.has_value();
        runtime[i].allow_motion = ax.allow_motion && ax.dc.has_value();
        runtime[i].statusword = 0x0250;
        cia402_init(&runtime[i].fsm);
        runtime[i].limits.max_speed = ax.max_speed.value_or(0);
        runtime[i].limits.max_accel = ax.max_accel.value_or(0);
        runtime[i].limits.max_jerk = ax.max_jerk.value_or(0);
        runtime[i].limits.mode = ax.trajectory;
        runtime[i].direction = ax.direction;
        if (ax.zero_counts) {
            runtime[i].zero = *ax.zero_counts;
            runtime[i].have_zero = true;
        }
    }
    VirtualMaster master;
    for (int i = 0; i < 2; ++i) {
        if (!runtime[i].enabled) continue;
        master.limits = runtime[i].limits;
        break;
    }
    LinearRuntime linear{};
    if (m_cfg.has_linear)
        linear_load_from_config(linear, m_cfg.linear, m_cfg.linear.enabled, true);
    BusSnapshot hello{};
    hello.sim = true;
    hello.exchange_ok = true;
    std::snprintf(hello.note, sizeof hello.note, "模拟域：未链接 IgH，不是现场硬件");
    fillSnap(hello, runtime, &linear, true);
    hello.master_s = master.s_cmd;
    publish(hello);

    uint32_t period = m_cfg.cycle_ns == 0 ? 1000000u : m_cfg.cycle_ns;
    timespec wakeup{};
    clock_gettime(CLOCK_MONOTONIC, &wakeup);
    uint32_t cycle = 0;
    while (m_run.load(std::memory_order_acquire)) {
        add_ns(wakeup, period);
        timespec now{};
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (before(wakeup, now)) {
            wakeup = now;
            add_ns(wakeup, period);
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wakeup, nullptr);
        ++cycle;
        uint64_t now_ns = (uint64_t)wakeup.tv_sec * 1000000000ull + (uint64_t)wakeup.tv_nsec;
        MotionCmd batch[9];
        int n = 0;
        uint8_t qsm = m_qs_mask.exchange(0);
        if (qsm) {
            batch[n].epoch = m_epoch.load();
            batch[n].type = CMD_QUICKSTOP;
            batch[n].axis_mask = qsm;
            batch[n].deadline_ns = 0;
            batch[n].seq = m_seq.fetch_add(1u);
            ++n;
        }
        while (n < 8 && m_cmds.pop(batch[n])) ++n;
        CycleStepResult step{};
        cycle_apply_cmds(runtime, batch, n, m_epoch.load(), now_ns, m_custom, step, &master, &linear);
        cycle_emit(runtime, period / 1e9, 1, m_custom, step, &master, &linear);
        for (int i = 0; i < 2; ++i) {
            if (!runtime[i].present) continue;
            /* 模拟域按控制字推进简化状态字，便于离线验收。 */
            uint16_t cw = step.axis[i].live ? step.axis[i].controlword : 0;
            Cia402State st = cia402_state_from_statusword(runtime[i].statusword);
            if (cw == 0x0002) runtime[i].statusword = 0x0007;
            else if (cw == 0x0006) runtime[i].statusword = 0x0021;
            else if (cw == 0x0007) runtime[i].statusword = 0x0023;
            else if (cw == 0x000F) runtime[i].statusword = 0x0027;
            else if (cw == 0x0000) runtime[i].statusword = 0x0250;
            if (cia402_state_from_statusword(runtime[i].statusword) == CIA402_OPERATION_ENABLED
                && step.axis[i].live)
                runtime[i].actual = step.axis[i].target;
            (void)st;
        }
        if (linear.present)
            linear_sim_follow(linear, step.linear, period / 1e9);
        cycle_observe_status(runtime, now_ns, 2000000000ull, step, &linear);
        cycle_update_target_flags(runtime, app_arrival_tol_counts(m_cfg), kPositionArrivalStreak);
        pushCmdResults(step.results, step.nresults);
        BusSnapshot snap{};
        snap.exchange_ok = true;
        snap.cycle = cycle;
        fillSnap(snap, runtime, &linear, true);
        snap.master_s = master.s_cmd;
        publish(snap);
    }
    {
        std::lock_guard<std::mutex> lk(m_phase_mu);
        if (m_phase.load() != IGH_PHASE_FAILED)
            m_phase.store(IGH_PHASE_STOPPED);
        m_phase_cv.notify_all();
    }
}
