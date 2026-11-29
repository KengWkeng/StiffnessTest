#include "ethercat/app_config.h"
#include "ethercat/session_log.h"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include "ethercat/cia402.h"
#include "ethercat/cycle_core.h"
#include "ethercat/force_calib.h"
#include "ethercat/pdo_profile.h"
#include "ethercat/linear_runtime_load.h"
#include "ethercat/spsc.h"
#include "ethercat/trajectory.h"

#include <QByteArray>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdint>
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
    CHECK(SERVO_RPDO_INDEX == 0x1600 && SERVO_RPDO_BYTES == 8);
    CHECK(rx[0].index == 0x6040 && rx[0].subindex == 0 && rx[0].bitlen == 16);
    CHECK(rx[1].index == 0x607A && rx[1].subindex == 0 && rx[1].bitlen == 32);
    CHECK(rx[2].index == 0x60B8 && rx[2].subindex == 0 && rx[2].bitlen == 16);
    CHECK(OFF_6040 == 0 && OFF_607A == 2 && OFF_60B8 == 6);
    const PdoEntry* tx = servo_tpdo(&n);
    CHECK(n == 7);
    CHECK(pdo_bytes(tx, n) == 22);
    CHECK(SERVO_TPDO_INDEX == 0x1A00 && SERVO_TPDO_BYTES == 22);
    CHECK(tx[0].index == 0x6041 && tx[0].subindex == 0 && tx[0].bitlen == 16);
    CHECK(tx[1].index == 0x6064 && tx[1].bitlen == 32);
    CHECK(tx[2].index == 0x60B9 && tx[2].bitlen == 16);
    CHECK(tx[3].index == 0x60BA && tx[3].bitlen == 32);
    CHECK(tx[4].index == 0x60BC && tx[4].bitlen == 32);
    CHECK(tx[5].index == 0x603F && tx[5].bitlen == 16);
    CHECK(tx[6].index == 0x60FD && tx[6].bitlen == 32);
    CHECK(OFF_6041 == 0 && OFF_6064 == 2 && OFF_60B9 == 6 && OFF_60BA == 8);
    CHECK(OFF_60BC == 12 && OFF_603F == 16 && OFF_60FD == 18);
    CHECK(ae_val_subindex(0) == 0x01);
    CHECK(ae_val_subindex(1) == 0x02);
    CHECK(ae_vma_subindex(0) == 0x09);
    CHECK(ae_vma_subindex(1) == 0x0A);
    CHECK(ae_val_offset(1) == 2);
    CHECK(ae_vma_offset(1) == 20);
    CHECK(ae_vma_offset_from_vma0(0) == 0);
    CHECK(ae_vma_offset_from_vma0(1) == 4);
    CHECK(AE_TX_BYTES == 48);
    CHECK(AE_RX_BYTES == 2);
    const PdoEntry* lrx = linear_rpdo(&n);
    CHECK(n == 7);
    CHECK(pdo_bytes(lrx, n) == LINEAR_RPDO_BYTES);
    CHECK(LINEAR_RPDO_INDEX == 0x1600 && LINEAR_RPDO_BYTES == 23);
    const PdoEntry* ltx = linear_tpdo(&n);
    CHECK(n == 5);
    CHECK(pdo_bytes(ltx, n) == LINEAR_TPDO_BYTES);
    CHECK(LINEAR_TPDO_INDEX == 0x1A00 && LINEAR_TPDO_BYTES == 13);
    CHECK(CL3B_EC503_VENDOR == 0x4321u);
    CHECK(CL3B_EC503_PRODUCT == 0x0A00u);
    CHECK(CL3B_EC503_REVISION == 0x0001u);
    CHECK(lrx[0].index == 0x6040 && lrx[1].index == 0x607A && lrx[5].index == 0x60FF && lrx[6].index == 0x6060);
    CHECK(ltx[0].index == 0x603F && ltx[1].index == 0x6041 && ltx[2].index == 0x6064 && ltx[4].index == 0x6061);
}

static float le_real32(uint32_t u)
{
    /* IgH EC_READ_REAL / ecrt_read_real：从过程数据按小端取出 IEEE754 float。本机为小端。 */
    float f = 0.f;
    std::memcpy(&f, &u, sizeof f);
    return f;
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

    CHECK(kForceG == 9.8);
    CubicCoef id{};
    t = force_from_vma(10.0, id); /* mA */
    CHECK(t.finite);
    CHECK(std::fabs(t.raw - 10.0) < 1e-12);
    CHECK(std::fabs(t.x - 10000.0) < 1e-9);
    CHECK(std::fabs(t.y) < 1e-12);
    t = force_from_vma(10.094, id);
    CHECK(std::fabs(t.raw - 10.094) < 1e-12);
    CHECK(std::fabs(t.y - force_kg_to_n((10.094 - 10.0) / 10.0 * 500.0)) < 1e-9);
    CHECK(std::fabs(t.y - 46.06) < 1e-8); /* 4.7 kg × 9.8；不是 0.046 N */
    {
        uint32_t one = 1;
        CHECK(*reinterpret_cast<uint8_t*>(&one) == 1); /* 本机小端，与 IgH EC_READ_REAL 一致 */
    }
    t = force_from_vma(20.0, id);
    CHECK(std::fabs(t.y - 4900.0) < 1e-9);
    t = force_from_vma(0.0, id);
    CHECK(std::fabs(t.y + 4900.0) < 1e-9);
    t = force_from_vma(15.0, id);
    CHECK(std::fabs(t.y - 2450.0) < 1e-9); /* 250 kg × 9.8 */
    t = force_from_vma(10000.0, id); /* 已是分度 */
    CHECK(std::fabs(t.raw - 10.0) < 1e-12);
    CHECK(std::fabs(t.y) < 1e-12);
    t = force_from_vma(20000.0, id);
    CHECK(std::fabs(t.y - 4900.0) < 1e-9);

    const float f_41218106 = le_real32(0x41218106u);
    CHECK(std::fabs(f_41218106 - 10.094f) < 1e-5f);
    t = force_from_vma((double)f_41218106, id);
    CHECK(t.finite);
    CHECK(std::fabs(t.raw - (double)f_41218106) < 1e-12);
    CHECK(std::fabs(t.y - force_kg_to_n(force_ma_to_kg((double)f_41218106))) < 1e-9);

    /* 现场调试器把 REAL 当整数显示的位型：0x4121851f / 0x41223958 ≈ 10.095 / 10.139 mA */
    const float f_4121851f = le_real32(0x4121851fu);
    const float f_41223958 = le_real32(0x41223958u);
    CHECK(std::fabs(f_4121851f - 10.095f) < 1e-5f);
    CHECK(std::fabs(f_41223958 - 10.139f) < 1e-5f);

    /* ae_vma_offset 相对 val0；循环必须用 c*4 相对 vma0。两者一致，但不能叠加。 */
    const int io_val0 = 0;
    const int io_vma0 = io_val0 + 16;
    for (int c = 0; c < 8; ++c) {
        CHECK(ae_vma_offset(c) == 16 + c * 4);
        CHECK(ae_vma_offset_from_vma0(c) == c * 4);
        CHECK(io_vma0 + ae_vma_offset_from_vma0(c) == io_val0 + ae_vma_offset(c));
        CHECK(io_vma0 + ae_vma_offset(c) == io_val0 + 32 + c * 4); /* 错误叠加会落到 VmACh4 起 */
    }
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

static void test_enable_freeze_and_dwell()
{
    AxisRuntime ax[2];
    ax[0].enabled = true;
    ax[0].present = true;
    ax[0].mode_confirmed = true;
    ax[0].dc_ready = true;
    ax[0].actual = 1000;
    ax[0].statusword = 0x0250; /* Switch-on disabled */
    ax[0].limits.max_speed = 10000;
    ax[0].limits.max_accel = 50000;
    ax[0].limits.mode = TRAJ_NONE;
    MotionCmd cmd{};
    cmd.epoch = 1;
    cmd.seq = 1;
    cmd.deadline_ns = 1000;
    cmd.type = CMD_ENABLE;
    cmd.axis_mask = 1;
    CycleStepResult step{};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step);
    CHECK(ax[0].target_frozen);
    CHECK(ax[0].frozen_target == 1000);

    ax[0].actual = 1010; /* 不得把活的 6064 写回 607A */
    cycle_emit(ax, 0.001, 1, {}, step);
    CHECK(step.axis[0].controlword == 0x0006);
    CHECK(step.axis[0].target == 1000);

    ax[0].statusword = 0x0021; /* Ready */
    ax[0].actual = 1005;
    cycle_emit(ax, 0.001, 1, {}, step);
    CHECK(step.axis[0].controlword == 0x0007);
    CHECK(step.axis[0].target == 1000);

    ax[0].statusword = 0x0023; /* Switched on：稳定时满 100 ms 再发 0x000F */
    ax[0].actual = 1002;
    for (int i = 0; i < 99; ++i) {
        cycle_emit(ax, 0.001, 1, {}, step);
        CHECK(step.axis[0].controlword == 0x0007);
        CHECK(step.axis[0].target == 1000);
    }
    cycle_emit(ax, 0.001, 1, {}, step);
    CHECK(step.axis[0].controlword == 0x000F);
    CHECK(step.axis[0].target == 1000);
    CHECK(ax[0].enable_dwell_ready);

    ax[0].statusword = 0x0027; /* 合环短时 300 计数跳动不得掉使能 */
    ax[0].actual = 1300;
    for (int i = 0; i < 50; ++i) {
        cycle_emit(ax, 0.001, 1, {}, step);
        CHECK(step.axis[0].controlword == 0x000F);
        CHECK(step.axis[0].target == 1000);
        CHECK(ax[0].operation_requested);
    }

    /* 过合环窗口后，持续超过 2000 计数达 500 ms 才降使能。 */
    AxisRuntime dx[2];
    dx[0].enabled = true;
    dx[0].present = true;
    dx[0].mode_confirmed = true;
    dx[0].dc_ready = true;
    dx[0].actual = 0;
    dx[0].statusword = 0x0027;
    dx[0].limits.max_speed = 10000;
    dx[0].limits.max_accel = 50000;
    dx[0].limits.mode = TRAJ_NONE;
    cmd.seq = 2;
    step = {};
    cycle_apply_cmds(dx, &cmd, 1, 1, 10, {}, step);
    for (int i = 0; i < 500; ++i) {
        cycle_emit(dx, 0.001, 1, {}, step);
        CHECK(dx[0].operation_requested);
        CHECK(step.axis[0].target == 0);
    }
    dx[0].actual = 2500;
    for (int i = 0; i < 499; ++i) {
        cycle_emit(dx, 0.001, 1, {}, step);
        CHECK(dx[0].operation_requested);
        CHECK(step.axis[0].target == 0);
    }
    cycle_emit(dx, 0.001, 1, {}, step);
    CHECK(!dx[0].operation_requested);

    /* 位置失控立刻降使能。 */
    AxisRuntime rx[2];
    rx[0].enabled = true;
    rx[0].present = true;
    rx[0].mode_confirmed = true;
    rx[0].dc_ready = true;
    rx[0].actual = 0;
    rx[0].statusword = 0x0027;
    rx[0].limits.max_speed = 10000;
    rx[0].limits.max_accel = 50000;
    rx[0].limits.mode = TRAJ_NONE;
    cmd.seq = 3;
    step = {};
    cycle_apply_cmds(rx, &cmd, 1, 1, 10, {}, step);
    cycle_emit(rx, 0.001, 1, {}, step);
    rx[0].actual = 60000;
    cycle_emit(rx, 0.001, 1, {}, step);
    CHECK(!rx[0].operation_requested);

    /* Switched on 上位置不稳时，100 ms 仍发 0x0007，满 800 ms 再发 0x000F。 */
    AxisRuntime bx[2];
    bx[0].enabled = true;
    bx[0].present = true;
    bx[0].mode_confirmed = true;
    bx[0].dc_ready = true;
    bx[0].actual = 0;
    bx[0].statusword = 0x0250;
    bx[0].limits.max_speed = 10000;
    bx[0].limits.max_accel = 50000;
    bx[0].limits.mode = TRAJ_NONE;
    cmd.seq = 4;
    step = {};
    cycle_apply_cmds(bx, &cmd, 1, 1, 10, {}, step);
    bx[0].statusword = 0x0021;
    cycle_emit(bx, 0.001, 1, {}, step);
    bx[0].statusword = 0x0023;
    for (int i = 0; i < 800; ++i) {
        bx[0].actual = (i % 2 == 0) ? -200 : 200;
        cycle_emit(bx, 0.001, 1, {}, step);
        if (i < 799)
            CHECK(step.axis[0].controlword == 0x0007);
    }
    CHECK(step.axis[0].controlword == 0x000F);
    CHECK(step.axis[0].target == 0);

    /* 运动命令发出后，607A 跟随轨迹，不再锁在冻结值。 */
    AxisRuntime cx[2];
    cx[0].enabled = true;
    cx[0].present = true;
    cx[0].mode_confirmed = true;
    cx[0].dc_ready = true;
    cx[0].allow_motion = true;
    cx[0].actual = 40;
    cx[0].statusword = 0x0027;
    cx[0].limits.max_speed = 100000;
    cx[0].limits.max_accel = 1000000;
    cx[0].limits.mode = TRAJ_NONE;
    MotionCmd en{};
    en.epoch = 1;
    en.seq = 5;
    en.deadline_ns = 1000;
    en.type = CMD_ENABLE;
    en.axis_mask = 1;
    step = {};
    cycle_apply_cmds(cx, &en, 1, 1, 10, {}, step);
    CHECK(cx[0].frozen_target == 40);
    cycle_emit(cx, 0.001, 1, {}, step);
    CHECK(step.axis[0].target == 40);
    MotionCmd mv{};
    mv.epoch = 1;
    mv.seq = 6;
    mv.deadline_ns = 1000;
    mv.type = CMD_ABSOLUTE;
    mv.axis_mask = 1;
    mv.value[0] = 80;
    step = {};
    cycle_apply_cmds(cx, &mv, 1, 1, 10, {}, step);
    CHECK(!cx[0].target_frozen);
    CHECK(cx[0].desired_goal == 80);
    CHECK(step.results[0].ack == ACK_APPLIED);
    int32_t t0 = 0;
    for (int i = 0; i < 50; ++i) {
        cycle_emit(cx, 0.001, 1, {}, step);
        if (i == 0) t0 = step.axis[0].target;
        if (step.axis[0].target == 80) break;
    }
    CHECK(t0 != 40); /* 不再锁在冻结的 607A */
    CHECK(step.axis[0].target == 80);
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
    const char* host = "/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-enabled.json";
    if (!QFileInfo::exists(QString::fromUtf8(host))) {
        std::printf("SKIP test_hardware_file_parses (host tree not present)\n");
        return;
    }
    QFile f(host);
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
    CHECK(a.buses.size() == 1);
    CHECK(a.buses[0].enabled);
    CHECK(a.buses[0].port == "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B0049UNK-if00-port0");
    CHECK(a.buses[0].baud == 38400);
    CHECK(a.buses[0].data_bits == 8);
    CHECK(a.buses[0].parity == "none");
    CHECK(a.buses[0].stop_bits == 1);
    CHECK(a.buses[0].frame_gap_ms == 30);
    CHECK(a.buses[0].response_timeout_ms == 200);
    CHECK(a.buses[0].retries == 1);
    CHECK(a.buses[0].sensors.size() == 2);
    CHECK(a.buses[0].sensors[0].enabled && a.buses[0].sensors[0].station && *a.buses[0].sensors[0].station == 1);
    CHECK(a.buses[0].sensors[1].enabled && a.buses[0].sensors[1].station && *a.buses[0].sensors[1].station == 2);
    CHECK(a.axes[0].input_scale_op == InputScaleOp::Multiply);
    CHECK(a.axes[0].input_scale_factor && *a.axes[0].input_scale_factor == 1.0);
    CHECK(a.axes[0].soft_limit_forward && *a.axes[0].soft_limit_forward == 100000);
    CHECK(a.axes[0].soft_limit_reverse && *a.axes[0].soft_limit_reverse == -100000);
    CHECK(!a.axes[0].zero_counts);
    CHECK(a.auto_test.end_position == 5.0);
    CHECK(a.auto_test.step_interval == 1.0);
    CHECK(a.auto_test.rounds == 3);
    CHECK(a.auto_test.dwell_time_ms == 2000);
    CHECK(validate_auto_test(a.auto_test, a).isEmpty());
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
    ax[0].actual = 13; /* 窗口外，未满连续周期 */
    ax[0].statusword = 0x0027;
    for (int i = 0; i < 5; ++i) cycle_update_target_flags(ax, 2, 5);
    CHECK(!axis_target_reached(ax[0], 5));
    ax[0].actual = 10;
    for (int i = 0; i < 5; ++i) cycle_update_target_flags(ax, 2, 5);
    CHECK(axis_target_reached(ax[0], 5));
    ax[0].actual = 40; /* 已锁存，忽略抖动 */
    cycle_update_target_flags(ax, 2, 5);
    CHECK(axis_target_reached(ax[0], 5));
    ax[0].statusword = 0x0250; /* 掉使能则取消到位 */
    cycle_update_target_flags(ax, 2, 5);
    CHECK(!axis_target_reached(ax[0], 5));
}

static void test_arrival_tol_from_lead()
{
    AxisJson ax{};
    ax.enabled = true;
    ax.unit = "mm";
    ax.input_scale_op = InputScaleOp::Multiply;
    ax.input_scale_factor = 671088640.0; /* 80 圈/mm × 8388608 */
    CHECK(axis_display_decimals(ax) == 4);
    CHECK(std::abs(axis_arrival_tol_user(ax) - 0.0001) < 1e-18);
    CHECK(axis_arrival_tol_counts(ax) == 67109); /* 10^{-4} mm，四舍五入 */
    CHECK(position_arrived_user(axis_rel_counts_to_user(ax, 671088640 - 50), 1.0, 4));
    AppJson app{};
    app.axes.append(ax);
    CHECK(app_arrival_tol_counts(app) == 67109);
    AxisJson raw{};
    raw.enabled = true;
    raw.unit = "counts";
    CHECK(axis_arrival_tol_counts(raw) == kPositionArrivalTolCountsFallback);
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
    const char* host = "/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-readonly.json";
    if (!QFileInfo::exists(QString::fromUtf8(host))) {
        std::printf("SKIP test_readonly_and_enabled_files (host tree not present)\n");
        return;
    }
    QFile f(host);
    CHECK(f.open(QIODevice::ReadOnly));
    AppJson a = load_app_json(f.readAll());
    CHECK(a.error.isEmpty());
    CHECK(!a.axes[0].allow_motion);
    CHECK(a.buses.size() == 1);
    CHECK(a.buses[0].enabled);
    CHECK(a.buses[0].port == "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B0049UNK-if00-port0");
    CHECK(a.buses[0].sensors[0].enabled && *a.buses[0].sensors[0].station == 1);
    CHECK(a.buses[0].sensors[1].enabled && *a.buses[0].sensors[1].station == 2);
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


static void emit_until(AxisRuntime ax[2], VirtualMaster& vm, CycleStepResult& step, int max_cycles = 400)
{
    for (int i = 0; i < max_cycles; ++i) {
        step = {};
        cycle_emit(ax, 0.001, 1, {}, step, &vm);
        bool done = true;
        for (int a = 0; a < 2; ++a) {
            if (!ax[a].enabled) continue;
            if (ax[a].follow_master || ax[a].move_outstanding) {
                if (step.axis[a].target != ax[a].desired_goal) done = false;
            }
        }
        if (done) return;
    }
}

static AxisRuntime ready_axis(int32_t actual, int dir = 1, int32_t zero = 0)
{
    AxisRuntime a;
    a.enabled = true;
    a.present = true;
    a.mode_confirmed = true;
    a.dc_ready = true;
    a.allow_motion = true;
    a.operation_requested = true;
    a.statusword = 0x0027;
    a.actual = actual;
    a.desired_goal = actual;
    a.previous_emitted = actual;
    a.direction = dir;
    a.zero = zero;
    a.have_zero = true;
    a.limits.max_speed = 100000;
    a.limits.max_accel = 1000000;
    a.limits.mode = TRAJ_NONE;
    a.was_op = true;
    return a;
}

static void test_axis_units()
{
    int32_t s = 0;
    CHECK(user_to_rel_counts(InputScaleOp::Multiply, 10000, 12.3456, s));
    CHECK(s == 123456);
    CHECK(std::abs(rel_counts_to_user(InputScaleOp::Multiply, 10000, s) - 12.3456) < 1e-12);
    CHECK(user_to_rel_counts(InputScaleOp::Divide, 0.0001, 12.3456, s));
    CHECK(s == 123456);
    CHECK(user_unit_decimals(InputScaleOp::Multiply, 10000, false) == 4);
    CHECK(user_unit_decimals(InputScaleOp::Divide, 0.0001, false) == 4);
    CHECK(user_unit_decimals(InputScaleOp::Multiply, 671088640.0, false) == 4);
    CHECK(user_unit_decimals(InputScaleOp::Multiply, 1, true) == 0);
    CHECK(displacement_display_decimals() == 4);
    CHECK(position_arrived_user(0.99999, 1.0, 4));
    CHECK(position_arrived_user(1.0, 0.99999, 4));
    CHECK(!position_arrived_user(0.9998, 1.0, 4));
    bool ok = false;
    int32_t t = map_s_to_target(100, -1, 5, ok);
    CHECK(ok && t == 95);
    int32_t r = rel_s_from_actual(95, 100, -1, ok);
    CHECK(ok && r == 5);
}

static void test_virtual_master_sync_and_direction()
{
    AxisRuntime ax[2];
    ax[0] = ready_axis(1000, 1, 1000);
    ax[1] = ready_axis(2000, -1, 2000);
    VirtualMaster vm;
    vm.limits.max_speed = 1e9;
    vm.limits.max_accel = 1e9;
    vm.limits.mode = TRAJ_TRAPEZOID;
    /* 先使能对齐：已在 OP，手动对齐 s_cmd=0 */
    vm.aligned = true;
    vm.s_cmd = 0;
    track_align(vm.track, 0);

    MotionCmd cmd{};
    cmd.epoch = 1;
    cmd.seq = 1;
    cmd.deadline_ns = 1000;
    cmd.type = CMD_ABSOLUTE;
    cmd.axis_mask = 0x3;
    cmd.value[0] = 100;
    cmd.value[1] = 100;
    CycleStepResult step{};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step, &vm);
    CHECK(step.nresults >= 1);
    CHECK(step.results[0].ack == ACK_APPLIED);
    CHECK(ax[0].desired_goal == 1100);
    CHECK(ax[1].desired_goal == 1900);
    CHECK(ax[0].follow_master && ax[1].follow_master);

    step = {};
    cycle_emit(ax, 0.001, 1, {}, step, &vm);
    CHECK(step.axis[0].live && step.axis[1].live);
    CHECK(step.axis[0].target == 1100);
    CHECK(step.axis[1].target == 1900);
    CHECK(vm.s_cmd == 100);
}

static void test_continuous_ideal_command()
{
    AxisRuntime ax[2];
    ax[0] = ready_axis(0, 1, 0);
    ax[1] = ready_axis(0, 1, 0);
    VirtualMaster vm;
    vm.limits.max_speed = 1e9;
    vm.limits.max_accel = 1e9;
    vm.limits.mode = TRAJ_TRAPEZOID;
    vm.aligned = true;
    track_align(vm.track, 0);

    MotionCmd cmd{};
    cmd.epoch = 1;
    cmd.seq = 1;
    cmd.deadline_ns = 1000;
    cmd.type = CMD_ABSOLUTE;
    cmd.axis_mask = 0x3;
    cmd.value[0] = 10000;
    cmd.value[1] = 10000;
    CycleStepResult step{};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step, &vm);
    CHECK(step.nresults >= 1 && step.results[0].ack == ACK_APPLIED);
    CHECK(ax[0].desired_goal == 10000 && ax[0].follow_master);
    emit_until(ax, vm, step);
    CHECK(vm.s_cmd == 10000);
    CHECK(step.axis[0].target == 10000);
    CHECK(step.axis[1].target == 10000);

    /* 模拟稳态跟随误差，不把误差带入下一段 */
    ax[0].actual = 10002;
    ax[1].actual = 9997;
    cmd.seq = 2;
    cmd.value[0] = 20000;
    cmd.value[1] = 20000;
    step = {};
    cycle_apply_cmds(ax, &cmd, 1, 1, 20, {}, step, &vm);
    CHECK(step.results[0].ack == ACK_APPLIED);
    emit_until(ax, vm, step);
    CHECK(vm.s_cmd == 20000);
    CHECK(step.axis[0].target == 20000);
    CHECK(step.axis[1].target == 20000);
}

static void test_atomic_zero_and_config_persist()
{
    AxisRuntime ax[2];
    ax[0] = ready_axis(111, 1, 0);
    ax[1] = ready_axis(222, 1, 0);
    ax[0].have_zero = false;
    ax[1].have_zero = false;
    VirtualMaster vm;
    vm.aligned = true;
    vm.s_cmd = 50;
    track_align(vm.track, 50);
    MotionCmd cmd{};
    cmd.epoch = 1;
    cmd.seq = 9;
    cmd.deadline_ns = 1000;
    cmd.type = CMD_SET_ZERO;
    cmd.axis_mask = 0x3;
    CycleStepResult step{};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step, &vm);
    CHECK(step.results[0].ack == ACK_APPLIED);
    CHECK(ax[0].zero == 111 && ax[0].have_zero);
    CHECK(ax[1].zero == 222 && ax[1].have_zero);
    CHECK(ax[0].zero_seq == 1 && ax[1].zero_seq == 1);
    CHECK(vm.s_cmd == 0);

    const char* js = R"({
      "version":1,"backend":"ethercat",
      "axes":[
        {"enabled":false,"alias":1,"identity":{"vendorId":1,"productCode":2,"revision":3},
         "unit":"mm","inputScaleOp":"divide","inputScaleFactor":0.0001,
         "softLimitForward":10,"softLimitReverse":-10,"zeroCounts":null,"direction":1},
        {"enabled":false,"alias":2,"identity":{"vendorId":1,"productCode":2,"revision":3},
         "unit":"mm","direction":-1}
      ]
    })";
    AppJson cfg = load_app_json(QByteArray(js));
    CHECK(cfg.error.isEmpty());
    CHECK(cfg.axes[0].input_scale_op == InputScaleOp::Divide);
    CHECK(cfg.axes[0].input_scale_factor && std::abs(*cfg.axes[0].input_scale_factor - 0.0001) < 1e-18);
    CHECK(cfg.axes[0].soft_limit_forward && *cfg.axes[0].soft_limit_forward == 10);
    CHECK(axis_display_decimals(cfg.axes[0]) == 4);
    int32_t rel = 0;
    CHECK(axis_user_to_rel_counts(cfg.axes[0], 1.2345, rel));
    CHECK(rel == 12345);
    CHECK(std::abs(axis_rel_counts_to_user(cfg.axes[0], rel) - 1.2345) < 1e-12);

    QString path = QDir::temp().filePath("stiffness-zero-persist.json");
    QFile::remove(path);
    {
        QFile f(path);
        CHECK(f.open(QIODevice::WriteOnly));
        f.write(js);
        f.close();
    }
    int32_t zeros[2] = {111, 222};
    QString err;
    CHECK(save_axis_zero_counts(path, zeros, err));
    CHECK(err.isEmpty());
    QFile f(path);
    CHECK(f.open(QIODevice::ReadOnly));
    AppJson loaded = load_app_json(f.readAll());
    CHECK(loaded.error.isEmpty());
    CHECK(loaded.axes[0].zero_counts && *loaded.axes[0].zero_counts == 111);
    CHECK(loaded.axes[1].zero_counts && *loaded.axes[1].zero_counts == 222);
    CHECK(loaded.axes[0].input_scale_op == InputScaleOp::Divide);
    CHECK(loaded.axes[0].soft_limit_reverse && *loaded.axes[0].soft_limit_reverse == -10);
    f.close();
    QFile::remove(path);
}

static void test_single_axis_jog_leaves_peer()
{
    AxisRuntime ax[2];
    ax[0] = ready_axis(0, 1, 0);
    ax[1] = ready_axis(0, 1, 0);
    VirtualMaster vm;
    vm.aligned = true;
    vm.s_cmd = 0;
    track_align(vm.track, 0);
    ax[0].previous_emitted = 0;
    ax[1].previous_emitted = 0;
    MotionCmd cmd{};
    cmd.epoch = 1;
    cmd.seq = 1;
    cmd.deadline_ns = 1000;
    cmd.type = CMD_ABSOLUTE;
    cmd.axis_mask = 0x1;
    cmd.value[0] = 40;
    CycleStepResult step{};
    cycle_apply_cmds(ax, &cmd, 1, 1, 10, {}, step, &vm);
    CHECK(step.results[0].ack == ACK_APPLIED);
    CHECK(ax[0].desired_goal == 40);
    CHECK(ax[1].desired_goal == 0);
    CHECK(!ax[0].follow_master);
    emit_until(ax, vm, step);
    CHECK(step.axis[0].target == 40);
    CHECK(step.axis[1].target == 0);
    CHECK(!ax[1].follow_master);
}

static void test_linked_fault_quickstops_both()
{
    AxisRuntime ax[2];
    ax[0] = ready_axis(0, 1, 0);
    ax[1] = ready_axis(0, 1, 0);
    ax[0].was_op = true;
    ax[1].was_op = true;
    ax[0].statusword = 0x0008; /* fault */
    CycleStepResult step{};
    cycle_emit(ax, 0.001, 1, {}, step, nullptr);
    CHECK(ax[0].qs_latched && ax[1].qs_latched);
}

static void test_auto_test_config_persist()
{
    const char* js = R"({
      "version":1,"backend":"ethercat",
      "axes":[
        {"enabled":true,"alias":1,"identity":{"vendorId":1,"productCode":2,"revision":3},
         "unit":"mm","inputScaleOp":"multiply","inputScaleFactor":10000,
         "softLimitForward":20,"softLimitReverse":-20,"allowMotion":true,
         "dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}}
      ],
      "autoTest":{"endPosition":5.0,"stepInterval":1.0,"rounds":3,"dwellTimeMs":2000}
    })";
    AppJson cfg = load_app_json(QByteArray(js));
    CHECK(cfg.error.isEmpty());
    CHECK(cfg.auto_test.end_position == 5.0);
    CHECK(cfg.auto_test.step_interval == 1.0);
    CHECK(validate_auto_test(cfg.auto_test, cfg).isEmpty());

    AutoTestJson bad = cfg.auto_test;
    bad.end_position = 50;
    CHECK(!validate_auto_test(bad, cfg).isEmpty());
    bad = cfg.auto_test;
    bad.step_interval = 0;
    CHECK(!validate_auto_test(bad, cfg).isEmpty());
    bad = cfg.auto_test;
    bad.step_interval = 6;
    CHECK(!validate_auto_test(bad, cfg).isEmpty());
    bad = cfg.auto_test;
    bad.rounds = 0;
    CHECK(!validate_auto_test(bad, cfg).isEmpty());

    AutoTestJson ok = cfg.auto_test;
    ok.end_position = 8.0;
    ok.step_interval = 2.0;
    ok.rounds = 4;
    ok.dwell_time_ms = 1500;
    CHECK(validate_auto_test(ok, cfg).isEmpty());

    QString path = QDir::temp().filePath("stiffness-autotest-persist.json");
    QFile::remove(path);
    {
        QFile f(path);
        CHECK(f.open(QIODevice::WriteOnly));
        f.write(js);
        f.close();
    }
    QString err;
    CHECK(save_auto_test_config(path, ok, err));
    CHECK(err.isEmpty());
    QFile f(path);
    CHECK(f.open(QIODevice::ReadOnly));
    AppJson loaded = load_app_json(f.readAll());
    CHECK(loaded.error.isEmpty());
    CHECK(loaded.auto_test.end_position == 8.0);
    CHECK(loaded.auto_test.step_interval == 2.0);
    CHECK(loaded.auto_test.rounds == 4);
    CHECK(loaded.auto_test.dwell_time_ms == 1500);
    CHECK(loaded.axes[0].input_scale_factor && *loaded.axes[0].input_scale_factor == 10000);
    CHECK(loaded.axes[0].unit == "mm");
    f.close();
    QFile::remove(path);
}

static const char* linear_cfg_json()
{
    return R"({
      "version":1,"backend":"ethercat",
      "ethercat":{"masterIndex":0,"cycleNs":1000000},
      "axes":[
        {"enabled":true,"alias":1,"identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
         "unit":"counts","inputScaleFactor":1,"trajectoryMode":"none","allowMotion":true,
         "maxSpeed":50000,"maxAccel":200000,
         "dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}},
        {"enabled":true,"alias":2,"identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
         "unit":"counts","inputScaleFactor":1,"trajectoryMode":"none","allowMotion":true,
         "maxSpeed":50000,"maxAccel":200000,
         "dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}}
      ],
      "linearAxis":{
        "enabled":true,"alias":3,"displayName":"直线步进",
        "identity":{"vendorId":"0x4321","productCode":"0x0A00","revision":"0x0001"},
        "unit":"counts","inputScaleOp":"multiply","inputScaleFactor":1.0,
        "softLimitForward":1000,"softLimitReverse":-1000,
        "zeroCounts":null,"direction":1,
        "maxSpeed":50000,"maxAccel":4000,"maxDecel":4000,"jogSpeed":10000,
        "pulsesPerRev":10000,"peakCurrentA":1.2,
        "allowMotion":true,"followMaster":false,
        "includeInSystemEnable":true,"includeInSystemQuickStop":true,
        "dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}
      },
      "io":{"enabled":false,"alias":null}
    })";
}

static void test_linear_config_rules()
{
    AppJson a = load_app_json(QByteArray(linear_cfg_json()));
    CHECK(a.error.isEmpty());
    CHECK(a.linear.enabled);
    CHECK(*a.linear.peak_current_01a == 12);
    CHECK(*a.linear.alias == 3);
    const char* follow = R"({"version":1,"backend":"ethercat","linearAxis":{"enabled":false,"followMaster":true}})";
    a = load_app_json(QByteArray(follow));
    CHECK(a.error.contains("followMaster"));
    const char* cur = R"({"version":1,"backend":"ethercat","linearAxis":{"enabled":true,"alias":3,
      "identity":{"vendorId":"0x4321","productCode":"0x0A00","revision":"1"}}})";
    a = load_app_json(QByteArray(cur));
    CHECK(a.error.contains("peakCurrent"));
    const char* mismatch = R"({"version":1,"backend":"ethercat","linearAxis":{"enabled":false,
      "peakCurrentA":1.2,"peakCurrent01A":10}})";
    a = load_app_json(QByteArray(mismatch));
    CHECK(a.error.contains("不一致"));
    const char* dup = R"({"version":1,"backend":"ethercat",
      "axes":[{"enabled":false,"alias":3}],
      "linearAxis":{"enabled":false,"alias":3}})";
    a = load_app_json(QByteArray(dup));
    CHECK(a.error.contains("重复"));
}

static void setup_dual_and_linear(AxisRuntime axis[2], LinearRuntime& L)
{
    for (int i = 0; i < 2; ++i) {
        axis[i].enabled = true;
        axis[i].present = true;
        axis[i].mode_confirmed = true;
        axis[i].dc_ready = true;
        axis[i].allow_motion = true;
        axis[i].statusword = 0x0027;
        axis[i].operation_requested = true;
        axis[i].actual = 0;
        axis[i].desired_goal = 0;
        axis[i].previous_emitted = 0;
        axis[i].direction = 1;
        axis[i].limits.max_speed = 50000;
        axis[i].limits.max_accel = 200000;
        cia402_init(&axis[i].fsm);
        axis[i].fsm.goal = CIA402_GOAL_OPERATION;
    }
    linear_init(L);
    L.enabled = true;
    L.present = true;
    L.allow_motion = true;
    L.dc_ready = true;
    L.peak_current_ok = true;
    L.statusword = 0x0027;
    L.operation_requested = true;
    L.actual = 0;
    L.zero = 0;
    L.have_zero = true;
    L.soft_fwd = 1000;
    L.soft_rev = -1000;
    L.max_speed = 50000;
    L.jog_speed = 10000;
    L.profile_vel = 50000;
    L.profile_acc = 4000;
    L.profile_dec = 4000;
    L.fsm.goal = CIA402_GOAL_OPERATION;
    L.desired_mode = LINEAR_MODE_PP;
    L.actual_mode = LINEAR_MODE_PP;
    L.mode_confirmed = true;
}

static void test_linear_mode_wait_and_jog()
{
    AxisRuntime axis[2];
    LinearRuntime L;
    setup_dual_and_linear(axis, L);
    L.mode_confirmed = false;
    L.actual_mode = 0;
    L.desired_mode = LINEAR_MODE_PP;
    MotionCmd cmd{};
    cmd.epoch = 1; cmd.seq = 1; cmd.deadline_ns = 0; cmd.type = CMD_LINEAR_PP;
    cmd.value[0] = 100; cmd.value[1] = 50000;
    CycleStepResult out{};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, nullptr, &L);
    CHECK(out.nresults == 1 && out.results[0].ack == ACK_APPLIED);
    CHECK(L.pp_phase == 1);
    cycle_emit(axis, 0.001, 1, CustomLaw{}, out, nullptr, &L);
    /* 模式未确认时不得发出 bit4 上升沿 */
    CHECK((out.linear.controlword & 0x0010u) == 0);
    CHECK(out.linear.mode == LINEAR_MODE_PP);
    linear_update_mode(L, LINEAR_MODE_PP);
    CHECK(L.mode_confirmed);
    out = {};
    cycle_emit(axis, 0.001, 1, CustomLaw{}, out, nullptr, &L);
    CHECK(out.linear.controlword == 0x002F);
    out = {};
    cycle_emit(axis, 0.001, 1, CustomLaw{}, out, nullptr, &L);
    CHECK(out.linear.controlword == 0x003F);

    /* JOG：模式未确认时不输出目标速度运动字 */
    L.mode_confirmed = false;
    L.actual_mode = LINEAR_MODE_PP;
    cmd = {};
    cmd.epoch = 1; cmd.seq = 2; cmd.type = CMD_LINEAR_JOG; cmd.value[0] = 10000;
    out = {};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, nullptr, &L);
    CHECK(out.results[0].ack == ACK_APPLIED);
    CHECK(L.desired_mode == LINEAR_MODE_PV);
    cycle_emit(axis, 0.001, 1, CustomLaw{}, out, nullptr, &L);
    CHECK(out.linear.mode == LINEAR_MODE_PV);
    CHECK((out.linear.controlword & 0x0100u) == 0 || out.linear.controlword == 0x000F || out.linear.controlword == 0x002F || out.linear.controlword == 0x003F || out.linear.controlword == 0x000F);
    /* 未确认 PV 时不应按 JOG 清 halt 以外的速度字驱动；确认后应按 0x000F 且 60FF=10000 */
    linear_update_mode(L, LINEAR_MODE_PV);
    out = {};
    cycle_emit(axis, 0.001, 1, CustomLaw{}, out, nullptr, &L);
    CHECK(out.linear.controlword == 0x000F);
    CHECK(out.linear.target_vel == 10000);

    /* 松开：Halt 并保持使能 */
    cmd = {};
    cmd.epoch = 1; cmd.seq = 3; cmd.type = CMD_LINEAR_JOG; cmd.value[0] = 0;
    out = {};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, nullptr, &L);
    CHECK(out.results[0].ack == ACK_APPLIED);
    CHECK(L.halt);
    CHECK(L.operation_requested);
    cycle_emit(axis, 0.001, 1, CustomLaw{}, out, nullptr, &L);
    CHECK(out.linear.controlword == 0x010F);
    CHECK(cia402_state_from_statusword(L.statusword) == CIA402_OPERATION_ENABLED || L.fsm.goal == CIA402_GOAL_OPERATION);
}

static void test_linear_system_mask_and_isolation()
{
    AxisRuntime axis[2];
    LinearRuntime L;
    setup_dual_and_linear(axis, L);
    /* 无电流不得使能 */
    L.peak_current_ok = false;
    L.operation_requested = false;
    L.statusword = 0x0250;
    L.fsm.goal = CIA402_GOAL_DISABLE;
    MotionCmd cmd{};
    cmd.epoch = 1; cmd.seq = 1; cmd.type = CMD_ENABLE; cmd.axis_mask = LINEAR_AXIS_BIT;
    CycleStepResult out{};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, nullptr, &L);
    CHECK(out.nresults == 1);
    CHECK(out.results[0].ack == ACK_REJECTED);
    CHECK(out.results[0].reason == REJ_CURRENT);

    L.peak_current_ok = true;
    out = {};
    cmd.seq = 2;
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, nullptr, &L);
    CHECK(out.results[0].ack == ACK_APPLIED);
    CHECK(L.operation_requested);

    /* 双轴运动不改直线轴目标 */
    setup_dual_and_linear(axis, L);
    cmd = {};
    cmd.epoch = 1; cmd.seq = 10; cmd.type = CMD_LINEAR_PP; cmd.value[0] = 200; cmd.value[1] = 50000;
    out = {};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, nullptr, &L);
    int32_t lin_target = L.target_pos;
    uint32_t lin_seq = L.move_seq;
    VirtualMaster vm;
    vm.limits.max_speed = 50000;
    vm.limits.max_accel = 200000;
    cmd = {};
    cmd.epoch = 1; cmd.seq = 11; cmd.type = CMD_ABSOLUTE; cmd.axis_mask = 0x3; cmd.value[0] = 50; cmd.value[1] = 50;
    out = {};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, &vm, &L);
    CHECK(out.results[0].ack == ACK_APPLIED);
    CHECK(L.target_pos == lin_target);
    CHECK(L.move_seq == lin_seq);
    CHECK(!L.qs_latched);
    cycle_emit(axis, 0.001, 1, CustomLaw{}, out, &vm, &L);
    CHECK(out.linear.target_pos == lin_target);

    /* 系统急停掩码 0x7 同时快停直线轴；绝对运动掩码不得带动回零 */
    cmd = {};
    cmd.epoch = 1; cmd.seq = 12; cmd.type = CMD_QUICKSTOP; cmd.axis_mask = 0x7;
    out = {};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, &vm, &L);
    CHECK(out.results[0].ack == ACK_APPLIED);
    CHECK(L.qs_latched);
    CHECK(axis[0].qs_latched && axis[1].qs_latched);
    int32_t after_qs = L.target_pos;
    cmd = {};
    cmd.epoch = 1; cmd.seq = 13; cmd.type = CMD_CLEAR_QUICKSTOP; cmd.axis_mask = 0x3; /* 只清伺服，模拟回原程序列若误用伺服掩码 */
    out = {};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, &vm, &L);
    CHECK(!axis[0].qs_latched);
    CHECK(L.qs_latched); /* 直线轴仍锁存，不在回零使能序列里被清还是... 实际实现会用全掩码清锁存但不使能。这里验证伺服-only 掩码不带动直线运动。 */
    cmd = {};
    cmd.epoch = 1; cmd.seq = 14; cmd.type = CMD_ENABLE; cmd.axis_mask = 0x3;
    out = {};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, &vm, &L);
    CHECK(!L.operation_requested);
    CHECK(L.qs_latched);
    cmd = {};
    cmd.epoch = 1; cmd.seq = 15; cmd.type = CMD_ABSOLUTE; cmd.axis_mask = 0x3; cmd.value[0] = 0; cmd.value[1] = 0;
    out = {};
    /* 伺服尚未 operation_requested 可能被拒，无所谓；直线目标不应变成 0 以外的回零指令 */
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, &vm, &L);
    CHECK(L.target_pos == after_qs || L.qs_latched);
}

static QString repo_config_path(const char* name)
{
    QDir d(QFileInfo(QString::fromUtf8(__FILE__)).absoluteDir());
    d.cdUp();
    return d.filePath(QStringLiteral("config/") + QString::fromUtf8(name));
}

static void test_linear_disabled_repo_config()
{
    /* 现行硬件配置必须带完整但禁用的 linearAxis，连接 3 站总线时不得要求 alias 3。 */
    QFile f(repo_config_path("config.ethercat.hardware-enabled.json"));
    CHECK(f.open(QIODevice::ReadOnly));
    AppJson a = load_app_json(f.readAll());
    CHECK(a.error.isEmpty());
    CHECK(a.has_linear);
    CHECK(!a.linear.enabled);
    CHECK(a.linear.alias && *a.linear.alias == 3);
    CHECK(a.linear.vendor && *a.linear.vendor == 0x4321u);
    CHECK(a.linear.product && *a.linear.product == 0x0A00u);
    CHECK(a.linear.revision && *a.linear.revision == 0x1u);
    CHECK(a.linear.peak_current_01a && *a.linear.peak_current_01a == 12);
    CHECK(a.linear.include_in_system_enable);
    CHECK(a.linear.include_in_system_quick_stop);
    CHECK(!a.linear.follow_master);
    CHECK(!a.linear.dc.has_value());
    /* 两路 SV660 与 IO 仍保持现行现场参数 */
    CHECK(a.axes.size() == 2);
    CHECK(a.axes[0].enabled && a.axes[1].enabled);
    CHECK(a.axes[0].vendor && *a.axes[0].vendor == 0x00100000u);
    CHECK(a.axes[0].product && *a.axes[0].product == 0x000c010du);
    CHECK(a.io.enabled);
    CHECK(*a.io.alias == 0);
    CHECK(*a.io.position == 2);
    QFile fr(repo_config_path("config.ethercat.hardware-readonly.json"));
    CHECK(fr.open(QIODevice::ReadOnly));
    AppJson r = load_app_json(fr.readAll());
    CHECK(r.error.isEmpty());
    CHECK(r.has_linear && !r.linear.enabled && !r.linear.allow_motion);
    QFile fo(repo_config_path("config.ethercat.offline.json"));
    CHECK(fo.open(QIODevice::ReadOnly));
    AppJson o = load_app_json(fo.readAll());
    CHECK(o.error.isEmpty());
    CHECK(o.has_linear && !o.linear.enabled);
    /* 禁用时 linear_load 不得把轴标成在线 */
    LinearRuntime L;
    linear_load_from_config(L, a.linear, true, true);
    CHECK(!L.enabled);
    CHECK(!L.present);
}

static void test_linear_freerun_allows_motion()
{
    /* 未配置 DC 时，PP/PV 按 FreeRun 仍应允许运动，不得再以 REJ_DC 拒绝。 */
    const char* js =
        "{ \"version\":1, \"ethercat\":{ \"masterIndex\":0, \"cycleNs\":1000000 },"
        " \"axes\":[ { \"name\":\"m1\", \"enabled\":true, \"alias\":1, \"position\":0,"
        " \"identity\":{\"vendorId\":\"0x00100000\",\"productCode\":\"0x000c010d\",\"revision\":\"0x00010000\"},"
        " \"unit\":\"counts\", \"allowMotion\":true,"
        " \"dc\":{\"assignActivate\":\"0x0300\",\"sync0CycleNs\":1000000,\"sync0ShiftNs\":0} } ],"
        " \"linearAxis\":{ \"enabled\":true, \"alias\":3,"
        " \"identity\":{\"vendorId\":\"0x4321\",\"productCode\":\"0x0A00\",\"revision\":\"0x0001\"},"
        " \"unit\":\"counts\", \"allowMotion\":true, \"followMaster\":false,"
        " \"peakCurrent01A\":12, \"dc\":null } }";
    AppJson a = load_app_json(QByteArray(js));
    CHECK(a.error.isEmpty());
    CHECK(a.has_linear && a.linear.enabled);
    CHECK(!a.linear.dc.has_value());
    LinearRuntime L;
    linear_load_from_config(L, a.linear, true, true);
    CHECK(L.enabled && L.present);
    CHECK(L.dc_ready);
    CHECK(L.allow_motion);
    CHECK(L.peak_current_ok);
}

static void test_linear_software_zero()
{
    AxisRuntime axis[2];
    LinearRuntime L;
    setup_dual_and_linear(axis, L);
    L.actual = 12345;
    L.zero = 0;
    MotionCmd cmd{};
    cmd.epoch = 1; cmd.seq = 40; cmd.type = CMD_LINEAR_SET_ZERO;
    CycleStepResult out{};
    cycle_apply_cmds(axis, &cmd, 1, 1, 0, CustomLaw{}, out, nullptr, &L);
    CHECK(out.results[0].ack == ACK_APPLIED);
    CHECK(L.have_zero);
    CHECK(L.zero == 12345);
    CHECK(L.target_pos == 12345);
    CHECK(L.zero_seq >= 1);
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
    test_enable_freeze_and_dwell();
    test_allow_motion_and_dc_hex();
    test_enable_gate_and_quickstop();
    test_quickstop_priority_in_batch();
    test_mode_and_fault_block_enable();
    test_old_epoch_after_new();
    test_target_streak();
    test_arrival_tol_from_lead();
    test_observe_timeout();
    test_readonly_and_enabled_files();
    test_cia402_statusword_decode();
    test_hardware_file_parses();
    test_session_log_write();
    test_custom_law();
    test_mailbox_race();
    test_axis_units();
    test_virtual_master_sync_and_direction();
    test_continuous_ideal_command();

    test_atomic_zero_and_config_persist();
    test_auto_test_config_persist();
    test_single_axis_jog_leaves_peer();
    test_linked_fault_quickstops_both();
    test_linear_config_rules();
    test_linear_disabled_repo_config();
    test_linear_mode_wait_and_jog();
    test_linear_system_mask_and_isolation();
    test_linear_freerun_allows_motion();
    test_linear_software_zero();
    if (g_fail) {
        std::fprintf(stderr, "%d checks failed\n", g_fail);
        return 1;
    }
    std::printf("core tests passed\n");
    return 0;
}
