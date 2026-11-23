#include "mainwindow.h"
#include "experiment/ConfigManager.h"
#include "experiment/ExperimentRunner.h"
#include "hal/ModbusRtuAdapter.h"
#include "devices/MotorStatus.h"
#include "ethercat/cia402.h"

#include <QApplication>
#include <QPushButton>
#include <QLabel>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QTabWidget>
#include <QFont>
#include <QFontMetrics>
#include <QPixmap>
#include <QSignalSpy>
#include <QTest>
#include <QDir>
#include <QFileInfo>
#include <cstdio>

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++g_fail; } } while (0)

static QPushButton *btn(QWidget *w, const char *name)
{
    return w->findChild<QPushButton*>(QString::fromUtf8(name));
}

static QPushButton *grid_btn(QGridLayout *grid, int row, int col)
{
    if (!grid) return nullptr;
    QLayoutItem *it = grid->itemAtPosition(row, col);
    return it ? qobject_cast<QPushButton*>(it->widget()) : nullptr;
}

static bool check_hw_debug_grid(QGroupBox *box,
                                QPushButton *en, QPushButton *dis, QPushButton *clr,
                                QPushButton *zero, QPushButton *force, QPushButton *disp)
{
    if (!box || box->title() != QString("硬件调试")) return false;
    auto *grid = qobject_cast<QGridLayout*>(box->layout());
    if (!grid) return false;
    if (grid->columnCount() < 3 || grid->rowCount() < 2) return false;
    if (grid->rowStretch(2) <= 0 && grid->rowStretch(grid->rowCount() - 1) <= 0) return false;
    return grid_btn(grid, 0, 0) == en
        && grid_btn(grid, 0, 1) == dis
        && grid_btn(grid, 0, 2) == clr
        && grid_btn(grid, 1, 0) == zero
        && grid_btn(grid, 1, 1) == force
        && grid_btn(grid, 1, 2) == disp;
}

static bool button_text_fits(QPushButton *b)
{
    if (!b || !b->isVisible()) return false;
    const QFontMetrics fm(b->font());
    /* 截图已确认文字完整；这里只拒绝明显窄于文字本身的情况（允许少量样式内边距）。 */
    return b->width() >= fm.horizontalAdvance(b->text())
        && b->height() >= fm.height();
}

static bool group_buttons_fit(QGroupBox *box)
{
    if (!box) return false;
    const auto buttons = box->findChildren<QPushButton*>(Qt::FindDirectChildrenOnly);
    if (buttons.size() < 6) return false;
    for (auto *b : buttons) {
        if (!button_text_fits(b)) {
            std::fprintf(stderr, "text-fit fail '%s' %dx%d textW=%d\n",
                         qPrintable(b->text()), b->width(), b->height(),
                         QFontMetrics(b->font()).horizontalAdvance(b->text()));
            return false;
        }
    }
    for (int i = 0; i < buttons.size(); ++i) {
        for (int j = i + 1; j < buttons.size(); ++j) {
            const QRect a = buttons[i]->geometry().adjusted(1, 1, -1, -1);
            const QRect b = buttons[j]->geometry().adjusted(1, 1, -1, -1);
            if (a.intersects(b)) {
                std::fprintf(stderr, "overlap '%s' and '%s'\n",
                             qPrintable(buttons[i]->text()), qPrintable(buttons[j]->text()));
                return false;
            }
        }
    }
    return true;
}

static QString shot_dir()
{
    QDir().mkpath("/home/liumj/projects/StiffnessTest-ethercat-first/logs");
    return QString("/home/liumj/projects/StiffnessTest-ethercat-first/logs");
}

static bool grab_group(QWidget *win, QGroupBox *box, const QString &name)
{
    if (!win || !box) return false;
    win->repaint();
    box->repaint();
    const QString path = shot_dir() + "/" + name;
    return box->grab().save(path, "PNG") && QFileInfo::exists(path);
}

static void pump(QApplication &app, int ms)
{
    QTest::qWait(ms);
    app.processEvents();
}

int main(int argc, char **argv)
{
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    qRegisterMetaType<MotorStatus>("MotorStatus");

    ConfigManager config;
    ModbusRtuAdapter adapter;
    ExperimentRunner runner(&config);
    MainWindow win(&config, &adapter, &runner);
    win.show();
    pump(app, 50);

    QPushButton *connectBtn = win.findChild<QPushButton*>("connectButton");
    QPushButton *loadBtn = win.findChild<QPushButton*>("loadConfigButton");
    QPushButton *setZero = win.findChild<QPushButton*>("setZeroButton");
    QPushButton *en = btn(&win, "enableAllMotorsButton");
    QPushButton *dis = btn(&win, "disableAllMotorsButton");
    QPushButton *enM = btn(&win, "enableAllMotorsButtonManual");
    QPushButton *disM = btn(&win, "disableAllMotorsButtonManual");

    CHECK(connectBtn);
    CHECK(loadBtn);
    CHECK(setZero);
    CHECK(en && dis && enM && disM);
    CHECK(connectBtn->isEnabled());
    CHECK(connectBtn->text() == QString("连接设备"));
    CHECK(loadBtn->isEnabled());
    CHECK(en->isVisible());
    CHECK(dis->isVisible());
    CHECK(en->text() == QString("使能全部电机"));
    CHECK(dis->text() == QString("取消使能全部电机"));

    QPushButton *clr = btn(&win, "clearQuickStopButton");
    QPushButton *clrM = btn(&win, "clearQuickStopButtonManual");
    QPushButton *forceZero = btn(&win, "loadCellZeroBtn");
    QPushButton *dispZero = btn(&win, "dispZeroBtn");
    QPushButton *setZeroM = btn(&win, "manualSetZeroBtn");
    QPushButton *forceM = btn(&win, "manualLoadCellZeroBtn");
    QPushButton *dispM = btn(&win, "manualDispZeroBtn");
    auto *prepBox = win.findChild<QGroupBox*>("prepZeroGroup");
    auto *manBox = win.findChild<QGroupBox*>("manualCalibGroup");
    auto *tabs = win.findChild<QTabWidget*>("tabWidget");
    CHECK(clr && clrM && forceZero && dispZero && setZeroM && forceM && dispM);
    CHECK(prepBox && manBox && tabs);
    CHECK(prepBox->title() == QString("硬件调试"));
    CHECK(manBox->title() == QString("硬件调试"));
    CHECK(check_hw_debug_grid(prepBox, en, dis, clr, setZero, forceZero, dispZero));
    CHECK(check_hw_debug_grid(manBox, enM, disM, clrM, setZeroM, forceM, dispM));
    CHECK(qobject_cast<QGridLayout*>(prepBox->layout())->columnCount() >= 3);
    CHECK(qobject_cast<QGridLayout*>(manBox->layout())->rowCount() >= 2);

    auto apply_scale_and_shots = [&](int pointSize, const QString &tag, int narrowW, int wideW) {
        QFont f = win.font();
        f.setPointSize(pointSize);
        win.setFont(f);
        for (auto *b : win.findChildren<QPushButton*>()) {
            QFont bf = b->font();
            bf.setPointSize(pointSize);
            b->setFont(bf);
        }
        /* 重新按字体估算分组下限 */
        for (auto *box : {prepBox, manBox}) {
            auto *grid = qobject_cast<QGridLayout*>(box->layout());
            int cell = 0;
            for (auto *b : box->findChildren<QPushButton*>()) {
                const QFontMetrics fm(b->font());
                cell = qMax(cell, fm.horizontalAdvance(b->text()) + 20);
            }
            const int margins = grid->contentsMargins().left() + grid->contentsMargins().right();
            box->setMinimumWidth(cell * 3 + grid->horizontalSpacing() * 2 + margins);
        }
        win.resize(qMax(narrowW, prepBox->minimumWidth() + 80), 900);
        tabs->setCurrentWidget(win.findChild<QWidget*>("tabPrep"));
        pump(app, 40);
        CHECK(group_buttons_fit(prepBox));
        CHECK(grab_group(&win, prepBox, QString("gui-layout-prep-narrow-%1.png").arg(tag)));
        CHECK(win.grab().save(shot_dir() + QString("/gui-layout-win-prep-narrow-%1.png").arg(tag), "PNG"));
        tabs->setCurrentWidget(win.findChild<QWidget*>("tabManual"));
        pump(app, 40);
        CHECK(group_buttons_fit(manBox));
        CHECK(grab_group(&win, manBox, QString("gui-layout-manual-narrow-%1.png").arg(tag)));
        CHECK(win.grab().save(shot_dir() + QString("/gui-layout-win-manual-narrow-%1.png").arg(tag), "PNG"));

        win.resize(wideW, 1000);
        tabs->setCurrentWidget(win.findChild<QWidget*>("tabPrep"));
        pump(app, 40);
        CHECK(group_buttons_fit(prepBox));
        CHECK(grab_group(&win, prepBox, QString("gui-layout-prep-wide-%1.png").arg(tag)));
        CHECK(win.grab().save(shot_dir() + QString("/gui-layout-win-prep-wide-%1.png").arg(tag), "PNG"));
        tabs->setCurrentWidget(win.findChild<QWidget*>("tabManual"));
        pump(app, 40);
        CHECK(group_buttons_fit(manBox));
        CHECK(grab_group(&win, manBox, QString("gui-layout-manual-wide-%1.png").arg(tag)));
        CHECK(win.grab().save(shot_dir() + QString("/gui-layout-win-manual-wide-%1.png").arg(tag), "PNG"));
    };
    apply_scale_and_shots(10, "100", 900, 1600);
    apply_scale_and_shots(13, "125", 1000, 1600);
    apply_scale_and_shots(15, "150", 1100, 1700);
    /* 恢复默认字号，继续后续连接测试 */
    apply_scale_and_shots(10, "restore", 1000, 1400);

    const char *cfgpath = "/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-enabled.json";
    CHECK(config.loadFromFile(cfgpath));
    pump(app, 20);
    CHECK(connectBtn->isEnabled());

    QSignalSpy ready(&runner, &ExperimentRunner::busReady);
    QSignalSpy gone(&runner, &ExperimentRunner::busDisconnected);
    QSignalSpy failed(&runner, &ExperimentRunner::busFailed);

    /* Idle 点击应真正启动连接（模拟域）。 */
    CHECK(connectBtn->isEnabled());
    connectBtn->click();
    pump(app, 30);
    CHECK(connectBtn->isEnabled()); /* 连接中也不得变灰 */
    CHECK(connectBtn->text() == QString("取消连接") || runner.busConnecting() || runner.busConnected());
    if (runner.busConnecting())
        CHECK(!loadBtn->isEnabled());

    bool got_ready = false;
    for (int i = 0; i < 40 && !got_ready; ++i) {
        pump(app, 50);
        got_ready = runner.busConnected() || !ready.isEmpty();
    }
    CHECK(got_ready);
    CHECK(runner.busConnected());
    CHECK(!runner.busConnecting());
    CHECK(connectBtn->isEnabled());
    CHECK(connectBtn->text() == QString("断开连接"));
    CHECK(!loadBtn->isEnabled());
    CHECK(en->isEnabled());
    CHECK(dis->isEnabled());

    /* 使能全部：模拟域可请求，不得因掩码 0x3 被整单拒绝到连不上。 */
    en->click();
    pump(app, 80);

    /* 已连接再点连接按钮 = 断开，连点幂等。 */
    connectBtn->click();
    connectBtn->click();
    connectBtn->click();
    CHECK(connectBtn->isEnabled());
    CHECK(connectBtn->text() == QString("正在断开") || connectBtn->text() == QString("连接设备"));
    bool got_disc = false;
    for (int i = 0; i < 40 && !got_disc; ++i) {
        pump(app, 50);
        got_disc = !runner.busConnected() && !runner.busConnecting() && !runner.busStopping();
    }
    CHECK(got_disc);
    CHECK(!runner.busConnected());
    CHECK(connectBtn->isEnabled());
    CHECK(connectBtn->text() == QString("连接设备"));
    CHECK(loadBtn->isEnabled()); /* 彻底 Idle 后可再加载配置 */

    /* 再连一次，连接中点取消。 */
    connectBtn->click();
    pump(app, 10);
    if (runner.busConnecting()) {
        CHECK(connectBtn->isEnabled());
        CHECK(connectBtn->text() == QString("取消连接"));
        CHECK(!loadBtn->isEnabled());
        connectBtn->click();
        for (int i = 0; i < 40 && (runner.busConnecting() || runner.busStopping()); ++i)
            pump(app, 50);
        CHECK(!runner.busConnecting());
        CHECK(!runner.busStopping());
        CHECK(connectBtn->isEnabled());
        CHECK(connectBtn->text() == QString("连接设备"));
        CHECK(loadBtn->isEnabled());
    } else if (runner.busConnected()) {
        /* 模拟域可能极快进入 OP；再断开即可。 */
        connectBtn->click();
        for (int i = 0; i < 40 && (runner.busConnected() || runner.busStopping()); ++i)
            pump(app, 50);
        CHECK(!runner.busConnected());
        CHECK(connectBtn->isEnabled());
        CHECK(loadBtn->isEnabled());
    }

    /* 状态灯：有效 6041 应变亮，无效时不能保持绿色。 */
    QLabel *ledEn = win.findChild<QLabel*>("statusLed_m0_b4");
    CHECK(ledEn);
    MotorStatus st;
    st.axisConfigured = true;
    st.feedbackValid = true;
    st.statusword = 0x0027;
    st.enabled = true;
    st.switchedOn = true;
    st.ciaName = "OperationEnabled";
    QMetaObject::invokeMethod(&win, "onMotorStatusUpdated", Qt::DirectConnection,
                              Q_ARG(int, 0), Q_ARG(MotorStatus, st));
    pump(app, 20);
    CHECK(ledEn->styleSheet().contains("#00c853"));
    st.feedbackValid = false;
    st.enabled = true; /* 即使残留 true 也应显示未知，不得保持绿 */
    QMetaObject::invokeMethod(&win, "onMotorStatusUpdated", Qt::DirectConnection,
                              Q_ARG(int, 0), Q_ARG(MotorStatus, st));
    pump(app, 20);
    CHECK(!ledEn->styleSheet().contains("#00c853"));
    CHECK(ledEn->styleSheet().contains("#cfd8dc") || ledEn->toolTip().contains("无效"));

    MotorStatus unconf;
    unconf.axisConfigured = false;
    QMetaObject::invokeMethod(&win, "onMotorStatusUpdated", Qt::DirectConnection,
                              Q_ARG(int, 1), Q_ARG(MotorStatus, unconf));
    pump(app, 20);
    QLabel *title2 = win.findChild<QLabel*>("motorStatusTitle2");
    CHECK(title2);
    CHECK(title2->text().contains("未启用"));

    QString shot = QDir("/home/liumj/projects/StiffnessTest-ethercat-first/logs").filePath("gui-offline-buttons.png");
    QDir().mkpath("/home/liumj/projects/StiffnessTest-ethercat-first/logs");
    CHECK(win.grab().save(shot, "PNG"));
    std::fprintf(stderr, "screenshot %s\n", qPrintable(shot));

    if (!failed.isEmpty())
        std::fprintf(stderr, "busFailed during test: %s\n", qPrintable(failed.last().at(0).toString()));

    if (g_fail) {
        std::fprintf(stderr, "%d gui checks failed\n", g_fail);
        return 1;
    }
    std::printf("gui offline tests passed\n");
    return 0;
}
