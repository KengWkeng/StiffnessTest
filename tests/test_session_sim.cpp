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
