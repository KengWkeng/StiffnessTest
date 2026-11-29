#include "ethercat/EthercatCycle.h"
#include "ethercat/igh_session.h"
#include "ethercat/cia402.h"
#include "ethercat/app_config.h"
#include "ethercat/session_log.h"
#include "devices/EthercatAxis.h"
#include <QCoreApplication>
#include <QDir>
#include <QByteArray>
#include <cstdio>
#include <cstring>
#include <thread>
#include <chrono>
#include <cmath>
#include <algorithm>

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++g_fail; } } while (0)

static AppJson sim_cfg(bool allow)
{
    const char* j = allow
        ? R"({"version":1,"backend":"ethercat","ethercat":{"masterIndex":0,"cycleNs":1000000},
             "axes":[{"enabled":true,"alias":1,"position":0,
               "identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
               "trajectoryMode":"none","maxSpeed":1000,"maxAccel":10000,
               "allowMotion":true,"dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}}]})"
        : R"({"version":1,"backend":"ethercat","ethercat":{"masterIndex":0,"cycleNs":1000000},
             "axes":[{"enabled":true,"alias":1,"position":0,
               "identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
               "trajectoryMode":"none","allowMotion":false,
               "dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}}]})";
    return load_app_json(QByteArray(j));
}


static AppJson sim_dual()
{
    const char* j = R"({"version":1,"backend":"ethercat","ethercat":{"masterIndex":0,"cycleNs":1000000},
      "axes":[
        {"enabled":true,"alias":1,"position":0,
         "identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
         "unit":"counts","inputScaleOp":"multiply","inputScaleFactor":1.0,
         "direction":1,"trajectoryMode":"trapezoidal","maxSpeed":100000,"maxAccel":1000000,
         "allowMotion":true,"dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}},
        {"enabled":true,"alias":2,"position":1,
         "identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
         "unit":"counts","inputScaleOp":"multiply","inputScaleFactor":1.0,
         "direction":-1,"trajectoryMode":"trapezoidal","maxSpeed":100000,"maxAccel":1000000,
         "allowMotion":true,"dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}}
      ]})";
    return load_app_json(QByteArray(j));
}

static void pump(QCoreApplication& app, int loops, int ms = 5)
{
    for (int i = 0; i < loops; ++i) {
        app.processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    }
}

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    QString dir = QDir::temp().filePath("stiffness-session-sim");
    QDir(dir).removeRecursively();
    session_log_start(qPrintable(dir), nullptr, "session-sim");

    EthercatCycle cycle;
    for (int n = 0; n < 8; ++n) {
        AppJson cfg = sim_cfg(true);
        CHECK(cfg.error.isEmpty());
        CHECK(cycle.start(cfg));
        int ph = cycle.waitForPhase(2000);
        CHECK(ph == IGH_PHASE_OPERATIONAL);
        CHECK(cycle.simMode());
        cycle.stopJoin();
        CHECK(!cycle.isRunning());
    }

    AppJson cfg = sim_cfg(true);
    CHECK(cycle.start(cfg));
    CHECK(cycle.waitForPhase(2000) == IGH_PHASE_OPERATIONAL);
    AxisJson ax = cfg.axes[0];
    EthercatAxis motor(0, ax, &cycle);
    motor.requestEnable();
    for (int i = 0; i < 40; ++i) {
        app.processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    BusSnapshot s{};
    CHECK(cycle.latest(s));
    CHECK(s.operation_enabled[0]);
    motor.moveToPosition(20, 0);
    for (int i = 0; i < 40; ++i) {
        app.processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    cycle.requestQuickStop(0x1);
    for (int i = 0; i < 40; ++i) {
        app.processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK(cycle.latest(s));
    CHECK(s.qs_latched[0] || s.qs_active[0] || s.cia_state[0] == CIA402_SWITCH_ON_DISABLED
          || s.cia_state[0] == CIA402_QUICK_STOP);
    motor.clearQuickStop();
    for (int i = 0; i < 20; ++i) {
        app.processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK(cycle.latest(s));
    CHECK(!s.qs_latched[0]);
    CHECK(!s.operation_enabled[0]); /* 解除锁存不得自动再使能 */
    cycle.stopJoin();


    /* 双轴单轨迹：归零后同步运动，方向 1/-1，同周期映射；连续指令不累积跟随误差。 */
    {
        AppJson dual = sim_dual();
        CHECK(dual.error.isEmpty());
        CHECK(cycle.start(dual));
        CHECK(cycle.waitForPhase(2000) == IGH_PHASE_OPERATIONAL);
        EthercatAxis m0(0, dual.axes[0], &cycle);
        EthercatAxis m1(1, dual.axes[1], &cycle);
        MotionCmd en{};
        en.type = CMD_ENABLE;
        en.axis_mask = 0x3;
        CHECK(cycle.submit(en));
        pump(app, 50);
        BusSnapshot s{};
        CHECK(cycle.latest(s));
        CHECK(s.operation_enabled[0] && s.operation_enabled[1]);
        int32_t a0 = s.actual[0], a1 = s.actual[1];
        MotionCmd z{};
        z.type = CMD_SET_ZERO;
        z.axis_mask = 0x3;
        CHECK(cycle.submit(z));
        pump(app, 30);
        CHECK(cycle.latest(s));
        CHECK(s.have_zero[0] && s.have_zero[1]);
        CHECK(s.zero[0] == a0 && s.zero[1] == a1);
        CHECK(s.master_s == 0);
        MotionCmd mv{};
        mv.type = CMD_ABSOLUTE;
        mv.axis_mask = 0x3;
        mv.value[0] = 50;
        mv.value[1] = 50;
        CHECK(cycle.submit(mv));
        pump(app, 80);
        CHECK(cycle.latest(s));
        CHECK(s.target[0] == s.zero[0] + 50);
        CHECK(s.target[1] == s.zero[1] - 50);
        CHECK(s.master_s == 50);
        /* 人为不同的实际位置（通过下一目标仍从理想 50 出发） */
        MotionCmd mv2{};
        mv2.type = CMD_ABSOLUTE;
        mv2.axis_mask = 0x3;
        mv2.value[0] = 80;
        mv2.value[1] = 80;
        CHECK(cycle.submit(mv2));
        pump(app, 80);
        CHECK(cycle.latest(s));
        CHECK(s.target[0] == s.zero[0] + 80);
        CHECK(s.target[1] == s.zero[1] - 80);
        CHECK(s.master_s == 80);
        cycle.stopJoin();
    }


    /* 急停刹停后清除快停、再使能，以配置 maxSpeed 同步回到相对 0。 */
    {
        const char* j = R"({"version":1,"backend":"ethercat","ethercat":{"masterIndex":0,"cycleNs":1000000},
          "axes":[{"enabled":true,"alias":1,"position":0,
            "identity":{"vendorId":"0x766","productCode":"0x402","revision":"0x204"},
            "unit":"counts","trajectoryMode":"none","maxSpeed":2000,"maxAccel":20000,
            "allowMotion":true,"dc":{"assignActivate":"0x0300","sync0CycleNs":1000000,"sync0ShiftNs":0}}]})";
        AppJson home = load_app_json(QByteArray(j));
        CHECK(home.error.isEmpty());
        CHECK(cycle.start(home));
        CHECK(cycle.waitForPhase(2000) == IGH_PHASE_OPERATIONAL);
        MotionCmd en{};
        en.type = CMD_ENABLE;
        en.axis_mask = 0x1;
        CHECK(cycle.submit(en));
        pump(app, 40);
        BusSnapshot s{};
        CHECK(cycle.latest(s));
        CHECK(s.operation_enabled[0]);
        MotionCmd z{};
        z.type = CMD_SET_ZERO;
        z.axis_mask = 0x1;
        CHECK(cycle.submit(z));
        pump(app, 20);
        MotionCmd mv{};
        mv.type = CMD_ABSOLUTE;
        mv.axis_mask = 0x1;
        mv.value[0] = 800;
        CHECK(cycle.submit(mv));
        pump(app, 80);
        CHECK(cycle.latest(s));
        CHECK(s.master_s == 800 || std::abs((int)s.master_s) >= 100);
        cycle.requestQuickStop(0x1);
        pump(app, 40);
        CHECK(cycle.latest(s));
        CHECK(s.qs_latched[0] || s.qs_active[0] || s.cia_state[0] == CIA402_QUICK_STOP
              || s.cia_state[0] == CIA402_SWITCH_ON_DISABLED);
        MotionCmd clr{};
        clr.type = CMD_CLEAR_QUICKSTOP;
        clr.axis_mask = 0x1;
        CHECK(cycle.submit(clr));
        pump(app, 30);
        CHECK(cycle.latest(s));
        CHECK(!s.qs_latched[0]);
        MotionCmd en2{};
        en2.type = CMD_ENABLE;
        en2.axis_mask = 0x1;
        CHECK(cycle.submit(en2));
        pump(app, 40);
        CHECK(cycle.latest(s));
        CHECK(s.operation_enabled[0]);
        const int32_t start_s = s.master_s;
        MotionCmd homeCmd{};
        homeCmd.type = CMD_ABSOLUTE;
        homeCmd.axis_mask = 0x1;
        homeCmd.value[0] = 0;
        CHECK(cycle.submit(homeCmd));
        double max_rate = 0;
        int32_t prev = start_s;
        bool arrived = false;
        for (int i = 0; i < 80; ++i) {
            pump(app, 1, 20);
            CHECK(cycle.latest(s));
            const double rate = std::abs((double)(s.master_s - prev)) / 0.020;
            max_rate = std::max(max_rate, rate);
            prev = s.master_s;
            if (s.master_s == 0 && (s.at_target[0] || std::abs((int)(s.actual[0] - s.zero[0])) <= 2)) {
                arrived = true;
                break;
            }
        }
        CHECK(arrived);
        CHECK(s.master_s == 0);
        /* 轨迹不超过配置 maxSpeed（留一点采样裕度）。 */
        CHECK(max_rate <= 2000 * 1.5 + 50);
        cycle.stopJoin();
    }

    /* 回原点过程中再次快停，应保持快停锁存、不再继续走回 0。 */
    {
        AppJson cfg2 = sim_cfg(true);
        CHECK(cycle.start(cfg2));
        CHECK(cycle.waitForPhase(2000) == IGH_PHASE_OPERATIONAL);
        MotionCmd en{};
        en.type = CMD_ENABLE;
        en.axis_mask = 0x1;
        CHECK(cycle.submit(en));
        pump(app, 40);
        MotionCmd mv{};
        mv.type = CMD_ABSOLUTE;
        mv.axis_mask = 0x1;
        mv.value[0] = 400;
        CHECK(cycle.submit(mv));
        pump(app, 80);
        cycle.requestQuickStop(0x1);
        pump(app, 30);
        MotionCmd clr{};
        clr.type = CMD_CLEAR_QUICKSTOP;
        clr.axis_mask = 0x1;
        CHECK(cycle.submit(clr));
        pump(app, 20);
        CHECK(cycle.submit(en));
        pump(app, 40);
        MotionCmd homeCmd{};
        homeCmd.type = CMD_ABSOLUTE;
        homeCmd.axis_mask = 0x1;
        homeCmd.value[0] = 0;
        CHECK(cycle.submit(homeCmd));
        pump(app, 5, 5);
        cycle.requestQuickStop(0x1);
        pump(app, 30);
        BusSnapshot s{};
        CHECK(cycle.latest(s));
        CHECK(s.qs_latched[0] || s.qs_active[0] || s.cia_state[0] == CIA402_QUICK_STOP
              || s.cia_state[0] == CIA402_SWITCH_ON_DISABLED);
        CHECK(!s.operation_enabled[0]);
        cycle.stopJoin();
    }

    AppJson deny = sim_cfg(false);
    CHECK(cycle.start(deny));
    CHECK(cycle.waitForPhase(2000) == IGH_PHASE_OPERATIONAL);
    EthercatAxis motor2(0, deny.axes[0], &cycle);
    motor2.requestEnable();
    for (int i = 0; i < 20; ++i) {
        app.processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK(cycle.latest(s));
    CHECK(!s.operation_enabled[0]);
    cycle.stopJoin();

    session_log_drain();
    session_log_close();
    if (g_fail) {
        std::fprintf(stderr, "%d checks failed\n", g_fail);
        return 1;
    }
    std::printf("session sim tests passed\n");
    return 0;
}
