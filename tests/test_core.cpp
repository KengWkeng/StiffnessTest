#include "ethercat/app_config.h"
#include "ethercat/session_log.h"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include "ethercat/cia402.h"
#include "ethercat/cycle_core.h"
#include "ethercat/force_calib.h"
#include "ethercat/pdo_profile.h"
#include "ethercat/spsc.h"
#include "ethercat/trajectory.h"

#include <QByteArray>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

static int g_fail = 0;

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)

static void test_pdo_sizes()
{
    int n = 0;
    const PdoEntry* rx = servo_rpdo(&n);
    CHECK(n == 3);
    CHECK(pdo_bytes(rx, n) == 8);
    CHECK(rx[0].index == 0x6040 && rx[0].bitlen == 16);
    CHECK(rx[1].index == 0x607A && rx[1].bitlen == 32);
    CHECK(rx[2].index == 0x60B8 && rx[2].bitlen == 16);
    const PdoEntry* tx = servo_tpdo(&n);
    CHECK(n == 7);
    CHECK(pdo_bytes(tx, n) == 22);
    CHECK(tx[3].index == 0x60BC && tx[3].bitlen == 32);
    CHECK(ae_val_subindex(0) == 0x01);
    CHECK(ae_val_subindex(1) == 0x02);
    CHECK(ae_vma_subindex(0) == 0x09);
    CHECK(ae_vma_subindex(1) == 0x0A);
    CHECK(ae_val_offset(1) == 2);
    CHECK(ae_vma_offset(1) == 20);
    CHECK(AE_TX_BYTES == 48);
    CHECK(AE_RX_BYTES == 2);
}

static void test_force()
{
    CubicCoef k;
    ForceTriple t = force_chain(1000, k);
    CHECK(t.finite);
    CHECK(t.raw == 1000);
    CHECK(t.x == 1000);
    CHECK(t.y == 1000);
    k.scale = 0.5;
    k.a = 0;
    k.b = 0;
    k.c = 2;
    k.d = 3;
    t = force_chain(4, k);
    CHECK(t.x == 2);
    CHECK(t.y == 7);
    k.a = 1e308;
    t = force_chain(1000, k);
    CHECK(!t.finite);
    CHECK(t.y == 0);
    k.a = 0;
    k.scale = std::nan("");
    t = force_chain(1, k);
    CHECK(!t.finite);
}

static void test_cia402()
{
    CHECK(cia402_state_from_statusword(0x0637) == CIA402_OPERATION_ENABLED);
    CHECK(cia402_state_from_statusword(0x0650) == CIA402_SWITCH_ON_DISABLED);
    Cia402Fsm fsm;
    cia402_init(&fsm);
    fsm.goal = CIA402_GOAL_OPERATION;
    CHECK(cia402_controlword(&fsm, CIA402_SWITCH_ON_DISABLED, 1) == 0x0006);
    CHECK(cia402_controlword(&fsm, CIA402_READY, 1) == 0x0007);
    CHECK(cia402_controlword(&fsm, CIA402_SWITCHED_ON, 1) == 0x000F);
    fsm.goal = CIA402_GOAL_DISABLE;
    CHECK(cia402_controlword(&fsm, CIA402_OPERATION_ENABLED, 1) == 0x0006);
    fsm.goal = CIA402_GOAL_QUICK_STOP;
    CHECK(cia402_controlword(&fsm, CIA402_SWITCH_ON_DISABLED, 1) == 0x0000);
}

static void test_json()
{
    const char* bad = R"({"version":1,"backend":"ethercat","axes":[{"enabled":true,"alias":null,"identity":{"vendorId":null,"productCode":null,"revision":null},"maxSpeed":null,"maxAccel":null}]})";
    AppJson a = load_app_json(QByteArray(bad));
    CHECK(!a.error.isEmpty());
    const char* dup = R"({"version":1,"backend":"ethercat","axes":[
      {"enabled":false,"alias":3,"identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},"maxSpeed":1,"maxAccel":1},
      {"enabled":false,"alias":3,"identity":{"vendorId":"0x1","productCode":"0x2","revision":"0x3"},"maxSpeed":1,"maxAccel":1}
    ]})";
    a = load_app_json(QByteArray(dup));
    CHECK(a.error.contains("重复"));
    const char* ok = R"({"version":1,"backend":"ethercat","ethercat":{"masterIndex":0,"cycleNs":1000000},
      "axes":[{"enabled":true,"alias":7,"identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
        "trajectoryMode":"s_curve","maxSpeed":1000,"maxAccel":10000,"maxJerk":100000,"countsPerUnit":null}],
      "io":{"enabled":false,"alias":null,"channels":[{"scale":1,"a":0,"b":0,"c":1,"d":0},{"scale":1,"a":0,"b":0,"c":1,"d":0}]}})";
    a = load_app_json(QByteArray(ok));
    CHECK(a.error.isEmpty());
    CHECK(a.axes.size() == 1);
    CHECK(a.axes[0].alias && *a.axes[0].alias == 7);
    CHECK(a.axes[0].trajectory == TRAJ_S_CURVE);
    CHECK(!a.axes[0].counts_per_unit);
    const char* jerk = R"({"version":1,"backend":"ethercat","axes":[{"enabled":true,"alias":4,
      "identity":{"vendorId":1,"productCode":2,"revision":3},"trajectoryMode":"s_curve","maxSpeed":1,"maxAccel":1,"maxJerk":null}]})";
    a = load_app_json(QByteArray(jerk));
    CHECK(a.error.contains("maxJerk"));
    const char* scale = R"({"version":1,"backend":"ethercat","io":{"enabled":false,"channels":[{"scale":null}]}})";
    a = load_app_json(QByteArray(scale));
    CHECK(!a.error.isEmpty());
    const char* io = R"({"version":1,"backend":"ethercat","io":{"enabled":true,"alias":8,"identity":{"vendorId":"0xB95","productCode":"0x0","revision":"0x01010116","moduleIdent":"0x04110830"},"channels":[{"scale":1,"a":0,"b":0,"c":1,"d":0},{"scale":1,"a":0,"b":0,"c":1,"d":0}]}})";
    a = load_app_json(QByteArray(io));
    CHECK(a.error.isEmpty());
    CHECK(a.io.product && *a.io.product == 0);
    CHECK(a.io.module_ident && *a.io.module_ident == 0x04110830u);
    const char* io_bad = R"({"version":1,"backend":"ethercat","io":{"enabled":true,"alias":8,"identity":{"vendorId":"0xB95","productCode":"0x0","revision":null,"moduleIdent":null}}})";
    a = load_app_json(QByteArray(io_bad));
    CHECK(a.error.contains("io.identity"));
    const char* io0_nopos = R"({"version":1,"backend":"ethercat","io":{"enabled":true,"alias":0,"identity":{"vendorId":"0xB95","productCode":"0x0","revision":"0x01010116","moduleIdent":"0x04110830"},"channels":[{"scale":1,"a":0,"b":0,"c":1,"d":0},{"scale":1,"a":0,"b":0,"c":1,"d":0}]}})";
    a = load_app_json(QByteArray(io0_nopos));
    CHECK(a.error.contains("io.position"));
    const char* field = R"({"version":1,"backend":"ethercat",
      "axes":[{"enabled":true,"alias":1,"position":0,"identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
        "trajectoryMode":"none","maxSpeed":null,"maxAccel":null}],
      "io":{"enabled":true,"alias":0,"position":1,"identity":{"vendorId":"0xB95","productCode":"0x0","revision":"0x01010116","moduleIdent":"0x04110830"},
        "channels":[{"scale":1,"a":0,"b":0,"c":1,"d":0},{"scale":1,"a":0,"b":0,"c":1,"d":0}]}})";
    a = load_app_json(QByteArray(field));
    CHECK(a.error.isEmpty());
    CHECK(a.axes[0].alias && *a.axes[0].alias == 1);
    CHECK(a.axes[0].position && *a.axes[0].position == 0);
    CHECK(a.io.alias && *a.io.alias == 0);
    CHECK(a.io.position && *a.io.position == 1);
    CHECK(a.io.product && *a.io.product == 0);
    CHECK(a.io.module_ident && *a.io.module_ident == 0x04110830u);
    CHECK(!a.axes[0].max_speed);
}

static void test_queue_and_epoch()
{
    SpscQueue<MotionCmd, 4> q;
    MotionCmd c{};
    c.seq = 1;
    c.epoch = 1;
    c.deadline_ns = 100;
    c.type = CMD_ABSOLUTE;
    c.axis_mask = 1;
    CHECK(q.push(c));
    c.seq = 2;
    CHECK(q.push(c));
    c.seq = 3;
    CHECK(q.push(c));
    c.seq = 4;
    CHECK(!q.push(c));
    MotionCmd out{};
    CHECK(q.pop(out) && out.seq == 1);

    AxisRuntime ax[2];
    ax[0].enabled = true;
    ax[0].present = true;
    ax[0].mode_confirmed = true;
    ax[0].dc_ready = true;
    ax[0].actual = 10;
    ax[1].enabled = false;
    MotionCmd cmds[2];
    std::memset(cmds, 0, sizeof cmds);
    cmds[0].epoch = 1;
    cmds[0].seq = 9;
    cmds[0].deadline_ns = 50;
    cmds[0].type = CMD_ABSOLUTE;
    cmds[0].axis_mask = 0x3;
    cmds[0].value[0] = 100;
    cmds[0].value[1] = 100;
    cmds[1] = cmds[0];
    cmds[1].seq = 10;
    cmds[1].epoch = 2;
    cmds[1].axis_mask = 1;
    cmds[1].deadline_ns = 10;
    CycleStepResult step{};
    cycle_apply_cmds(ax, cmds, 2, 2, 20, {}, step);
    CHECK(step.nresults == 2);
    CHECK(step.results[0].ack == ACK_OLD_EPOCH);
    CHECK(step.results[1].ack == ACK_EXPIRED);
    CHECK(ax[0].desired_goal == 0);

    cmds[0].epoch = 3;
    cmds[0].seq = 11;
    cmds[0].deadline_ns = 1000;
    cmds[0].axis_mask = 1;
    cmds[0].type = CMD_DELTA;
    cmds[0].value[0] = 5;
    ax[0].desired_goal = 10;
    ax[0].operation_requested = true;
    step = {};
    cycle_apply_cmds(ax, cmds, 1, 3, 20, {}, step);
    CHECK(step.results[0].ack == ACK_APPLIED);
    CHECK(ax[0].desired_goal == 15);
    cycle_apply_cmds(ax, cmds, 1, 3, 20, {}, step);
    CHECK(ax[0].desired_goal == 20);
    /* 同一条命令对象被再次提交才再加。调用方不得每拍重放同一 seq。 */
}

static void test_tracks()
{
    AxisTrack tr;
    track_align(tr, 0);
    track_set_goal(tr, 1000);
    TrackLimits lim;
    lim.max_speed = 100;
    lim.max_accel = 100;
    lim.mode = TRAJ_NONE;
    double prev = 0;
    bool jumped = false;
    for (int i = 0; i < 400; ++i) {
        double p = track_step(tr, lim, 0.05);
        if (p - prev > lim.max_speed * 0.05 + 1) jumped = true;
        prev = p;
    }
    CHECK(!jumped);
    CHECK(std::abs(tr.pos - 1000) < 2);

    track_align(tr, 0);
    track_set_goal(tr, 50);
    lim.mode = TRAJ_TRAPEZOID;
    lim.max_speed = 1000;
    lim.max_accel = 100;
    double peak = 0;
    for (int i = 0; i < 200; ++i) {
        track_step(tr, lim, 0.01);
        peak = std::max(peak, std::abs(tr.vel));
    }
    CHECK(peak < std::sqrt(50 * 100) + 5);
    CHECK(std::abs(tr.pos - 50) < 1.5);

    track_align(tr, 0);
    track_set_goal(tr, 5000);
    lim.mode = TRAJ_S_CURVE;
    lim.max_jerk = 200;
    lim.max_accel = 500;
    lim.max_speed = 200;
    track_step(tr, lim, 0.01);
    CHECK(std::abs(tr.acc) <= lim.max_jerk * 0.01 + 1e-6);

    track_align(tr, 0);
    track_set_goal(tr, 400);
    lim.mode = TRAJ_TRAPEZOID;
    lim.max_speed = 80;
    lim.max_accel = 40;
    for (int i = 0; i < 30; ++i) track_step(tr, lim, 0.02);
    double mid = tr.pos;
    track_set_goal(tr, -200);
    int flips = 0;
    double err = tr.goal - tr.pos;
    for (int i = 0; i < 400; ++i) {
        track_step(tr, lim, 0.02);
        double e2 = tr.goal - tr.pos;
        if (err * e2 < 0 && std::abs(e2) > 2) ++flips;
        err = e2;
    }
    CHECK(flips < 3);
    CHECK(std::abs(tr.pos + 200) < 3);
    CHECK(mid > 0);
}

static void test_enable_align()
{
    AxisRuntime ax[2];
    ax[0].enabled = true;
    ax[0].present = true;
    ax[0].mode_confirmed = true;
    ax[0].dc_ready = true;
    ax[0].actual = 42;
    ax[0].statusword = 0x0637;
    ax[0].limits.max_speed = 1000;
    ax[0].limits.max_accel = 5000;
    ax[0].limits.mode = TRAJ_NONE;
    MotionCmd cmd{};
    cmd.epoch = 1;
    cmd.seq = 1;
    cmd.deadline_ns = 1000;
    cmd.type = CMD_ENABLE;
    cmd.axis_mask = 1;
    CycleStepResult step{};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(ax[0].desired_goal == 42);
    CHECK(ax[0].previous_emitted == 42);
    ax[0].statusword = 0x0027;
    cycle_emit(ax, 0.001, 1, {}, step);
    CHECK(step.axis[0].target == 42);
    CHECK(step.axis[0].probe == 0);
    CHECK(step.axis[0].controlword == 0x000F);
    ax[0].desired_goal = 80;
    cmd.seq = 2;
    step = {};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(ax[0].desired_goal == 80);

    AxisRuntime dual[2];
    dual[0].enabled = true;
    dual[0].present = true;
    dual[0].mode_confirmed = true;
    dual[0].dc_ready = true;
    dual[1].enabled = false;
    MotionCmd both{};
    both.epoch = 1;
    both.seq = 3;
    both.deadline_ns = 1000;
    both.type = CMD_ABSOLUTE;
    both.axis_mask = 0x3;
    both.value[0] = 9;
    step = {};
    cycle_apply_cmds(dual, &both, 1, 1, 10, {}, step);
    CHECK(step.results[0].ack == ACK_REJECTED);
    CHECK(dual[0].desired_goal == 0);
}

static void custom_step(void*, const int32_t* act, double goal[2]) noexcept
{
    goal[0] = (double)act[0] + 1.0;
    goal[1] = 0;
}

static void test_custom_law()
{
    AxisRuntime ax[2];
    ax[0].enabled = true;
    ax[0].present = true;
    ax[0].mode_confirmed = true;
    ax[0].dc_ready = true;
    ax[0].allow_motion = true;
    ax[0].operation_requested = true;
    ax[0].custom_law = true;
    ax[0].statusword = 0x0027;
    ax[0].actual = 0;
    ax[0].desired_goal = 100000;
    ax[0].limits.max_speed = 1e9;
    ax[0].limits.max_accel = 1e9;
    ax[0].limits.mode = TRAJ_TRAPEZOID;
    track_align(ax[0].track, 0);
    track_set_goal(ax[0].track, 100000);
    CustomLaw law;
    law.step = custom_step;
    CycleStepResult step{};
    cycle_emit(ax, 0.001, 1, law, step);
    CHECK(step.axis[0].target == 1);
    CHECK(std::abs(ax[0].track.goal - 1.0) < 1e-6);
}

static void test_mailbox_race()
{
    TripleBuffer<int> buf;
    std::atomic<int> bad{0};
    std::thread prod([&] {
        for (int i = 1; i <= 20000; ++i) {
            buf.publish(i);
        }
    });
    std::thread cons([&] {
        int last = 0;
        for (int n = 0; n < 20000; ++n) {
            int v = 0;
            if (!buf.load(v)) continue;
            if (v < last) bad.fetch_add(1);
            last = v;
        }
    });
    prod.join();
    cons.join();
    CHECK(bad.load() == 0);
}

/* extra tests inserted */

static void test_allow_motion_and_dc_hex()
{
    const char* j = R"({
      "version":1,"backend":"ethercat",
      "axes":[{"enabled":true,"alias":1,"position":0,
        "identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
        "trajectoryMode":"none","allowMotion":false,
        "dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}}]
    })";
    AppJson a = load_app_json(j);
    CHECK(a.error.isEmpty());
    CHECK(!a.axes[0].allow_motion);
    CHECK(a.axes[0].dc);
    CHECK(a.axes[0].dc->assign_activate == 0x0300);
    CHECK(a.axes[0].dc->sync0_cycle_ns == 1000000u);
}

static void test_hardware_file_parses()
{
    QFile f("/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-enabled.json");
    CHECK(f.open(QIODevice::ReadOnly));
    AppJson a = load_app_json(f.readAll());
    CHECK(a.error.isEmpty());
    CHECK(a.ethercat);
    CHECK(a.axes[0].enabled);
    CHECK(*a.axes[0].alias == 1);
    CHECK(*a.axes[0].position == 0);
    CHECK(a.axes[0].allow_motion);
    CHECK(a.axes[0].unit == "counts");
    CHECK(!a.axes[0].counts_per_unit);
    CHECK(a.axes[0].max_speed && *a.axes[0].max_speed == 50000);
    CHECK(a.axes[0].dc && a.axes[0].dc->assign_activate == 0x0300);
    CHECK(a.io.enabled);
    CHECK(*a.io.alias == 0);
    CHECK(*a.io.position == 1);
    CHECK(!a.axes[1].enabled);
}

static void test_session_log_write()
{
    QString dir = QDir::temp().filePath("stiffness-log-test");
    QDir(dir).removeRecursively();
    QDir().mkpath(dir);
    session_log_start(qPrintable(dir), "/tmp/demo.json", "test-version");
    session_log_line(LOG_INFO, "test", "axis0", "hello");
    RtEvent ev{};
    ev.kind = RT_NOTE;
    ev.cycle = 3;
    ev.mono_ns = 42;
    std::snprintf(ev.text, sizeof ev.text, "rt-note");
    CHECK(rt_log_push(ev));
    session_log_drain();
    const char* path = session_log_path();
    CHECK(path && path[0]);
    QFile f(QString::fromUtf8(path));
    CHECK(f.open(QIODevice::ReadOnly));
    QByteArray all = f.readAll();
    CHECK(all.contains("test-version"));
    CHECK(all.contains("/tmp/demo.json"));
    CHECK(all.contains("hello"));
    CHECK(all.contains("rt-note"));
    CHECK(all.contains("CST"));
    session_log_close();
}



static void test_enable_gate_and_quickstop()
{
    AxisRuntime ax[2];
    ax[0].enabled = true;
    ax[0].present = true;
    ax[0].mode_confirmed = true;
    ax[0].dc_ready = true;
    ax[0].allow_motion = false;
    ax[0].statusword = 0x0027;
    MotionCmd cmd{};
    cmd.epoch = 1; cmd.seq = 1; cmd.deadline_ns = 1000; cmd.axis_mask = 1;
    cmd.type = CMD_ENABLE;
    CycleStepResult step{};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(step.results[0].ack == ACK_REJECTED);
    CHECK(step.results[0].reason == REJ_ALLOW_MOTION);

    cmd.type = CMD_DISABLE;
    cmd.seq = 2;
    step = {};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(step.results[0].ack == ACK_APPLIED);

    cmd.type = CMD_QUICKSTOP;
    cmd.seq = 3;
    step = {};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(step.results[0].ack == ACK_APPLIED);
    CHECK(ax[0].qs_latched);
    CHECK(ax[0].qs_sdo_want);
    CHECK(!ax[0].operation_requested);

    cmd.type = CMD_ENABLE;
    cmd.seq = 4;
    ax[0].allow_motion = true;
    step = {};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(step.results[0].ack == ACK_REJECTED);
    CHECK(step.results[0].reason == REJ_QS_LATCHED);

    cmd.type = CMD_ABSOLUTE;
    cmd.seq = 5;
    cmd.value[0] = 99;
    step = {};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(step.results[0].ack == ACK_REJECTED);

    cmd.type = CMD_CLEAR_QUICKSTOP;
    cmd.seq = 6;
    ax[0].actual = 123;
    step = {};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(step.results[0].ack == ACK_APPLIED);
    CHECK(!ax[0].qs_latched);
    CHECK(ax[0].desired_goal == 123);
    CHECK(!ax[0].operation_requested);

    /* 移动不得暗含使能 */
    cmd.type = CMD_ABSOLUTE;
    cmd.seq = 7;
    cmd.value[0] = 50;
    step = {};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(step.results[0].ack == ACK_REJECTED);
    CHECK(step.results[0].reason == REJ_NOT_ENABLED);
}

static void test_quickstop_priority_in_batch()
{
    AxisRuntime ax[2];
    ax[0].enabled = true;
    ax[0].present = true;
    ax[0].mode_confirmed = true;
    ax[0].dc_ready = true;
    ax[0].allow_motion = true;
    ax[0].operation_requested = true;
    ax[0].statusword = 0x0027;
    MotionCmd cmds[2];
    cmds[0].epoch = 1; cmds[0].seq = 1; cmds[0].deadline_ns = 1000;
    cmds[0].type = CMD_ABSOLUTE; cmds[0].axis_mask = 1; cmds[0].value[0] = 800;
    cmds[1].epoch = 1; cmds[1].seq = 2; cmds[1].deadline_ns = 1000;
    cmds[1].type = CMD_QUICKSTOP; cmds[1].axis_mask = 1;
    CycleStepResult step{};
    cycle_apply_cmds(ax, cmds, 2, 1, 10, {}, step);
    CHECK(ax[0].qs_latched);
    CHECK(ax[0].fsm.goal == CIA402_GOAL_QUICK_STOP);
}

static void test_mode_and_fault_block_enable()
{
    AxisRuntime ax[2];
    ax[0].enabled = true;
    ax[0].present = true;
    ax[0].mode_confirmed = false;
    ax[0].dc_ready = true;
    ax[0].allow_motion = true;
    MotionCmd cmd{};
    cmd.epoch = 1; cmd.seq = 1; cmd.deadline_ns = 1000; cmd.axis_mask = 1; cmd.type = CMD_ENABLE;
    CycleStepResult step{};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(step.results[0].reason == REJ_MODE);
    ax[0].mode_confirmed = true;
    ax[0].statusword = 0x0008; /* fault */
    step = {};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(step.results[0].reason == REJ_FAULT);
}

static void test_old_epoch_after_new()
{
    AxisRuntime ax[2];
    ax[0].enabled = true; ax[0].present = true;
    ax[0].mode_confirmed = true; ax[0].dc_ready = true; ax[0].allow_motion = true;
    MotionCmd cmd{};
    cmd.epoch = 1; cmd.seq = 1; cmd.type = CMD_DISABLE; cmd.axis_mask = 1;
    CycleStepResult step{};
    cycle_apply_cmds(ax, &cmd, 1, 2, 10, {}, step);
    CHECK(step.results[0].ack == ACK_OLD_EPOCH);
}

static void test_target_streak()
{
    AxisRuntime ax[2];
    ax[0].enabled = true; ax[0].present = true;
    ax[0].move_outstanding = true;
    ax[0].desired_goal = 10;
    ax[0].actual = 10;
    ax[0].statusword = 0x0027;
    for (int i = 0; i < 5; ++i) cycle_update_target_flags(ax, 2, 5);
    CHECK(axis_target_reached(ax[0], 5));
    ax[0].actual = 40;
    cycle_update_target_flags(ax, 2, 5);
    CHECK(!axis_target_reached(ax[0], 5));
}

static void test_observe_timeout()
{
    AxisRuntime ax[2];
    ax[0].enabled = true; ax[0].present = true;
    ax[0].pending_seq = 9;
    ax[0].pending_type = CMD_ENABLE;
    ax[0].pending_since_ns = 10;
    ax[0].statusword = 0x0250;
    CycleStepResult step{};
    cycle_observe_status(ax, 10 + 2000000001ull, 2000000000ull, step);
    CHECK(step.nresults == 1);
    CHECK(step.results[0].ack == ACK_TIMEOUT);
}

static void test_readonly_and_enabled_files()
{
    QFile f("/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-readonly.json");
    CHECK(f.open(QIODevice::ReadOnly));
    AppJson a = load_app_json(f.readAll());
    CHECK(a.error.isEmpty());
    CHECK(!a.axes[0].allow_motion);
}


static void test_cia402_statusword_decode()
{
    /* 典型 0x0250：Switch On Disabled + voltage + remote */
    auto v = cia402_decode_statusword(0x0250);
    CHECK(v.state == CIA402_SWITCH_ON_DISABLED);
    CHECK(v.pattern_known);
    CHECK(v.switch_on_disabled);
    CHECK(!v.operation_enabled);
    CHECK(!v.quick_stop_active);
    CHECK(!v.fault);
    CHECK(v.voltage_enabled);

    /* Operation Enabled：0x0027 = bits 0,1,2,5 */
    v = cia402_decode_statusword(0x0027);
    CHECK(v.state == CIA402_OPERATION_ENABLED);
    CHECK(v.operation_enabled);
    CHECK(v.switched_on);
    CHECK(!v.quick_stop_active);

    /* Quick Stop Active：bit5 为低，mask 0x006F == 0x0007，不是随便看 bit5 */
    v = cia402_decode_statusword(0x0007);
    CHECK(v.state == CIA402_QUICK_STOP);
    CHECK(v.quick_stop_active);
    CHECK(!v.operation_enabled);
    v = cia402_decode_statusword(0x0027);
    CHECK(!v.quick_stop_active);

    /* Fault 0x0008 */
    v = cia402_decode_statusword(0x0008);
    CHECK(v.state == CIA402_FAULT);
    CHECK(v.fault);
    CHECK(!v.operation_enabled);

    /* Switched On 0x0023 */
    v = cia402_decode_statusword(0x0233);
    CHECK(v.state == CIA402_SWITCHED_ON);
    CHECK(v.switched_on);
    CHECK(!v.operation_enabled);

    /* 非法组合：不为已知状态 */
    v = cia402_decode_statusword(0x0001); /* only bit0, not a full Ready pattern without bit5 rules */
    /* Ready is 0x0021 (0x0021 & 0x006F = 0x0021). 0x0001 -> 0x0001 unknown or not ready? */
    /* mask 0x006F of 0x0001 is 0x0001, not matching 0x0000 NotReady (xxxx x0xx 0000 would be 0). So UNKNOWN */
    CHECK(v.state == CIA402_UNKNOWN || v.state == CIA402_NOT_READY);
    if (v.state == CIA402_UNKNOWN) CHECK(!v.pattern_known);
    CHECK(!v.operation_enabled);
}

int main()
{
    test_pdo_sizes();
    test_force();
    test_cia402();
    test_json();
    test_queue_and_epoch();
    test_tracks();
    test_enable_align();
    test_allow_motion_and_dc_hex();
    test_enable_gate_and_quickstop();
    test_quickstop_priority_in_batch();
    test_mode_and_fault_block_enable();
    test_old_epoch_after_new();
    test_target_streak();
    test_observe_timeout();
    test_readonly_and_enabled_files();
    test_cia402_statusword_decode();
    test_hardware_file_parses();
    test_session_log_write();
    test_custom_law();
    test_mailbox_race();
    if (g_fail) {
        std::fprintf(stderr, "%d checks failed\n", g_fail);
        return 1;
    }
    std::printf("core tests passed\n");
    return 0;
}
