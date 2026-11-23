#include "mainwindow.h"
#include "experiment/ConfigManager.h"
#include "experiment/ExperimentRunner.h"
#include "hal/ModbusRtuAdapter.h"
#include "devices/MotorStatus.h"

#include <QApplication>
#include <QPushButton>
#include <QTest>
#include <QProcess>
#include <cstdio>
#include <functional>

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++g_fail; } } while (0)

static void pump(QApplication &app, int ms)
{
    QTest::qWait(ms);
    app.processEvents();
}

static bool wait_until(QApplication &app, const std::function<bool()> &pred, int ms)
{
    const int step = 50;
    int waited = 0;
    while (waited < ms) {
        if (pred()) return true;
        QTest::qWait(step);
        app.processEvents();
        waited += step;
    }
    return pred();
}

static QString ethercat_master_text()
{
    QProcess p;
    p.start("/usr/bin/ethercat", QStringList() << "master");
    if (!p.waitForFinished(3000)) return QString();
    return QString::fromLocal8Bit(p.readAllStandardOutput());
}

static bool master_idle()
{
    const QString t = ethercat_master_text();
    return t.contains("Phase: Idle") && t.contains("Active: no");
}

static bool runner_idle(ExperimentRunner &runner)
{
    return !runner.busConnected() && !runner.busConnecting() && !runner.busStopping();
}

int main(int argc, char **argv)
{
    qputenv("QT_QPA_PLATFORM", "offscreen");
    setvbuf(stdout, nullptr, _IONBF, 0);
    setvbuf(stderr, nullptr, _IONBF, 0);

    QApplication app(argc, argv);
    qRegisterMetaType<MotorStatus>("MotorStatus");

    if (!master_idle()) {
        std::fprintf(stderr, "SKIP 主站非 Idle，不抢占：\n%s\n", qPrintable(ethercat_master_text()));
        return 2;
    }

    ConfigManager config;
    ModbusRtuAdapter adapter;
    ExperimentRunner runner(&config);
    MainWindow win(&config, &adapter, &runner);
    win.show();
    pump(app, 50);

    auto *connectBtn = win.findChild<QPushButton*>("connectButton");
    auto *loadBtn = win.findChild<QPushButton*>("loadConfigButton");
    CHECK(connectBtn);
    CHECK(loadBtn);
    CHECK(connectBtn->isEnabled());
    CHECK(loadBtn->isEnabled());
    CHECK(connectBtn->text() == QString("连接设备"));

    const char *cfgpath =
        "/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-readonly.json";
    CHECK(config.loadFromFile(cfgpath));
    pump(app, 20);

    /* 1) Idle 点击连接，等待真实 IgH 进入 OP。不使能、不运动。 */
    QTest::mouseClick(connectBtn, Qt::LeftButton);
    pump(app, 30);
    CHECK(connectBtn->isEnabled());
    CHECK(connectBtn->text() == QString("取消连接") || runner.busConnecting() || runner.busConnected());
    CHECK(!loadBtn->isEnabled());

    const bool connected = wait_until(app, [&] { return runner.busConnected(); }, 30000);
    if (!connected) {
        std::fprintf(stderr, "FAIL 30s 内未进入 Connected。connecting=%d stopping=%d\n",
                     runner.busConnecting(), runner.busStopping());
        ++g_fail;
    } else {
        std::printf("connected ok, button='%s' enabled=%d loadEnabled=%d\n",
                    qPrintable(connectBtn->text()), connectBtn->isEnabled(), loadBtn->isEnabled());
        CHECK(connectBtn->isEnabled());
        CHECK(connectBtn->text() == QString("断开连接"));
        CHECK(!loadBtn->isEnabled());
        win.grab().save("/home/liumj/projects/StiffnessTest-ethercat-first/logs/gui-igh-connected.png");
    }

    /* 2) 断开：清理完成前连点必须幂等（不得新建 session）。 */
    if (runner.busConnected() || runner.busConnecting()) {
        QTest::mouseClick(connectBtn, Qt::LeftButton);
        pump(app, 0);
        CHECK(connectBtn->isEnabled());
        const bool still_cleanup = runner.busStopping() || connectBtn->text() == QString("正在断开");
        if (still_cleanup) {
            QTest::mouseClick(connectBtn, Qt::LeftButton);
            QTest::mouseClick(connectBtn, Qt::LeftButton);
            CHECK(connectBtn->isEnabled());
            CHECK(runner.busStopping());
            CHECK(connectBtn->text() == QString("正在断开"));
            CHECK(!loadBtn->isEnabled());
            std::printf("disconnect in-flight clicks stayed idempotent\n");
        } else {
            std::printf("cleanup already finished before second click (ok if release was fast)\n");
        }
        const bool idle = wait_until(app, [&] { return runner_idle(runner); }, 20000);
        CHECK(idle);
        CHECK(connectBtn->isEnabled());
        CHECK(connectBtn->text() == QString("连接设备"));
        CHECK(loadBtn->isEnabled());
        CHECK(wait_until(app, [] { return master_idle(); }, 5000));
        std::printf("disconnect ok, master idle=%d\n", master_idle());
    }

    /* 3) 再次连接后立刻取消，必须释放主站。 */
    CHECK(runner_idle(runner));
    QTest::mouseClick(connectBtn, Qt::LeftButton);
    const bool saw_connecting = wait_until(app, [&] {
        return runner.busConnecting() || connectBtn->text() == QString("取消连接") || runner.busConnected();
    }, 3000);
    CHECK(saw_connecting);
    CHECK(connectBtn->isEnabled());
    if (runner.busConnecting() || connectBtn->text() == QString("取消连接")) {
        CHECK(!loadBtn->isEnabled());
        QTest::mouseClick(connectBtn, Qt::LeftButton);
        const bool cancelled_idle = wait_until(app, [&] { return runner_idle(runner); }, 20000);
        CHECK(cancelled_idle);
        CHECK(connectBtn->isEnabled());
        CHECK(connectBtn->text() == QString("连接设备"));
        CHECK(loadBtn->isEnabled());
        CHECK(wait_until(app, [] { return master_idle(); }, 5000));
        std::printf("cancel mid-connect ok, master idle=%d\n", master_idle());
    } else if (runner.busConnected()) {
        std::printf("connect finished before cancel window; disconnecting instead\n");
        CHECK(connectBtn->isEnabled());
        QTest::mouseClick(connectBtn, Qt::LeftButton);
        CHECK(wait_until(app, [&] { return runner_idle(runner); }, 20000));
        CHECK(loadBtn->isEnabled());
        CHECK(wait_until(app, [] { return master_idle(); }, 5000));
    } else {
        std::fprintf(stderr, "FAIL 第二次点击连接后既未 Connecting 也未 Connected\n");
        ++g_fail;
    }

    /* 4) 取消后再连一次并断开，验证同一 MainWindow 可重连。 */
    if (runner_idle(runner) && connectBtn->isEnabled()) {
        QTest::mouseClick(connectBtn, Qt::LeftButton);
        const bool recon = wait_until(app, [&] { return runner.busConnected(); }, 30000);
        CHECK(recon);
        CHECK(connectBtn->isEnabled());
        CHECK(connectBtn->text() == QString("断开连接"));
        CHECK(!loadBtn->isEnabled());
        std::printf("reconnect ok\n");
        QTest::mouseClick(connectBtn, Qt::LeftButton);
        CHECK(wait_until(app, [&] { return runner_idle(runner); }, 20000));
        CHECK(connectBtn->text() == QString("连接设备"));
        CHECK(loadBtn->isEnabled());
        CHECK(wait_until(app, [] { return master_idle(); }, 5000));
        std::printf("reconnect-disconnect ok, master idle=%d\n", master_idle());
    }

    if (runner.busConnected() || runner.busConnecting() || runner.busStopping()) {
        runner.disconnectBus();
        wait_until(app, [&] { return runner_idle(runner); }, 20000);
    }
    pump(app, 200);
    const bool idle_end = master_idle();
    std::printf("final master idle=%d fail=%d\n", idle_end, g_fail);
    if (!idle_end) ++g_fail;

    if (g_fail) {
        std::fprintf(stderr, "gui igh lifecycle tests FAILED (%d)\n", g_fail);
        return 1;
    }
    std::printf("gui igh lifecycle tests passed\n");
    return 0;
}
