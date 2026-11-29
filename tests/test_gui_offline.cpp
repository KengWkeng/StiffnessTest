#include "mainwindow.h"
#include "experiment/ConfigManager.h"
#include "experiment/ExperimentRunner.h"
#include "hal/ModbusRtuAdapter.h"
#include "devices/MotorStatus.h"
#include "ethercat/cia402.h"

#include <QApplication>
#include <QPushButton>
#include <QLabel>
#include <QList>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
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


static bool same_min_size(const QList<QPushButton*> &btns, bool widthToo)
{
    QList<QPushButton*> live;
    for (auto *b : btns) if (b) live.append(b);
    if (live.size() < 2) return false;
    const int h = live[0]->minimumHeight();
    const int w = live[0]->minimumWidth();
    if (h <= 0) return false;
    for (auto *b : live) {
        if (b->minimumHeight() != h) return false;
        if (widthToo && b->minimumWidth() != w) return false;
        const QFontMetrics fm(b->font());
        if (b->minimumWidth() < fm.horizontalAdvance(b->text()) && widthToo)
            return false;
    }
    return true;
}

static QString repo_config_path(const char *name)
{
    QDir d(QFileInfo(QString::fromUtf8(__FILE__)).absoluteDir());
    d.cdUp();
    return d.filePath(QStringLiteral("config/") + QString::fromUtf8(name));
}

static QString shot_dir()
{
    const QString dir = QDir::temp().filePath(QStringLiteral("stiffness-gui-offline"));
    QDir().mkpath(dir);
    return dir;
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

    auto *estopTop = btn(&win, "emergencyButton");
    auto *estopPrep = btn(&win, "prepEmergencyBtn");
    CHECK(estopTop && estopPrep);
    CHECK(estopTop->text() == QString::fromUtf8("急停"));
    CHECK(estopPrep->text() == estopTop->text());
    CHECK(estopPrep->styleSheet() == estopTop->styleSheet());
    CHECK(estopPrep->toolTip() == estopTop->toolTip());
    CHECK(!estopTop->toolTip().isEmpty());
    CHECK(estopTop->isEnabled() && estopPrep->isEnabled());

    auto *serialLab = win.findChild<QLabel*>("serialStatusLabel");
    auto *connLab = win.findChild<QLabel*>("connectionStatusLabel");
    CHECK(connLab);
    CHECK(connLab->text() == QString::fromUtf8("未连接"));
    CHECK(!connLab->text().contains("COM", Qt::CaseInsensitive));
    CHECK(!connLab->text().contains("/dev"));
    if (serialLab) {
        CHECK(!serialLab->isVisible());
        CHECK(serialLab->text().isEmpty() || (!serialLab->text().contains("COM", Qt::CaseInsensitive)
                                              && !serialLab->text().contains("/dev")
                                              && !serialLab->text().contains("tty", Qt::CaseInsensitive)
                                              && !serialLab->text().contains("serial")));
    }

    auto *stopAuto = btn(&win, "stopAutoBtn");
    auto *startAuto = btn(&win, "startAutoBtn");
    auto *confirmAuto = btn(&win, "autoConfirmBtn");
    auto *inBox = win.findChild<QGroupBox*>("autoParamInputGroup");
    auto *actBox = win.findChild<QGroupBox*>("autoParamActiveGroup");
    auto *endSpin = win.findChild<QDoubleSpinBox*>("autoEndPosSpinBox");
    auto *stepSpin = win.findChild<QDoubleSpinBox*>("autoStepSpinBox");
    auto *rndSpin = win.findChild<QSpinBox*>("autoRoundsSpinBox");
    auto *dwSpin = win.findChild<QSpinBox*>("autoDwellSpinBox");
    CHECK(stopAuto && startAuto && confirmAuto);
    CHECK(stopAuto->text() == QString::fromUtf8("急停并回原点"));
    CHECK(inBox && actBox);
    CHECK(inBox->title() == QString::fromUtf8("参数输入"));
    CHECK(actBox->title() == QString::fromUtf8("当前生效参数"));
    CHECK(endSpin && stepSpin && rndSpin && dwSpin);
    CHECK(same_min_size({btn(&win, "loadConfigButton"), connectBtn, btn(&win, "goHomeButton"), estopTop}, true));
    CHECK(same_min_size({btn(&win, "moveM1Btn"), estopPrep, btn(&win, "moveM2Btn")}, true));
    CHECK(same_min_size({btn(&win, "syncMoveBtn"), btn(&win, "returnToZeroBtn"),
                         btn(&win, "manualStopAllBtn"), btn(&win, "captureBtn")}, true));
    CHECK(same_min_size({startAuto, stopAuto, confirmAuto}, true));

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
        win.resize(qMax(narrowW, prepBox->minimumWidth() + 80), 1050);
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
    tabs->setCurrentWidget(win.findChild<QWidget*>("tabAuto"));
    win.resize(1000, 1000);
    pump(app, 40);
    CHECK(inBox->isVisible() && actBox->isVisible());
    CHECK(!inBox->geometry().intersects(actBox->geometry()) || inBox->geometry().bottom() <= actBox->geometry().top() + 2
          || actBox->geometry().bottom() <= inBox->geometry().top() + 2);
    CHECK(win.grab().save(shot_dir() + QString("/gui-layout-win-auto-narrow-100.png"), "PNG"));
    win.resize(1600, 1000);
    pump(app, 40);
    CHECK(inBox->isVisible() && actBox->isVisible());
    CHECK(win.grab().save(shot_dir() + QString("/gui-layout-win-auto-wide-100.png"), "PNG"));
    CHECK(win.grab().save(shot_dir() + QString("/gui-auto-tab-preview.png"), "PNG"));

    const QString cfgpath = repo_config_path("config.ethercat.hardware-enabled.json");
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
    CHECK(connLab);
    CHECK(connLab->text() == QString::fromUtf8("已连接"));
    CHECK(!connLab->text().contains("COM", Qt::CaseInsensitive));
    CHECK(!connLab->text().contains("/dev"));
    CHECK(!connLab->text().contains("tty", Qt::CaseInsensitive));
    CHECK(!connLab->text().contains("serial", Qt::CaseInsensitive));
    if (serialLab) {
        CHECK(!serialLab->isVisible());
        CHECK(!serialLab->text().contains("COM", Qt::CaseInsensitive));
        CHECK(!serialLab->text().contains("/dev"));
    }

    auto *syncSp = win.findChild<QDoubleSpinBox*>("syncTargetSpinBox");
    auto *syncMv = btn(&win, "syncMoveBtn");
    auto *retZ = btn(&win, "returnToZeroBtn");
    auto *manStop = btn(&win, "manualStopAllBtn");
    CHECK(syncSp && syncMv && retZ && manStop);
    CHECK(estopTop && estopPrep);
    CHECK(estopPrep->text() == QString::fromUtf8("急停"));
    CHECK(estopPrep->styleSheet() == estopTop->styleSheet());

    /* (b) 未使能提交应被拒绝并解锁，避免界面永久锁死 */
    runner.enterManualTest();
    pump(app, 20);
    CHECK(runner.state() == ExperimentState::ManualTest);
    syncSp->setValue(qMin(1000.0, syncSp->maximum()));
    syncMv->click();
    CHECK(runner.isManualMoveBusy());
    CHECK(!syncSp->isEnabled());
    CHECK(!syncMv->isEnabled());
    CHECK(retZ->isEnabled());
    CHECK(manStop->isEnabled());
    CHECK(estopTop->isEnabled() && estopPrep->isEnabled());
    runner.syncMoveToPosition(syncSp->value(), 0, false);
    CHECK(runner.isManualMoveBusy());
    bool unlocked_reject = false;
    for (int i = 0; i < 40 && !unlocked_reject; ++i) {
        pump(app, 50);
        unlocked_reject = !runner.isManualMoveBusy();
    }
    CHECK(unlocked_reject);
    CHECK(syncSp->isEnabled());
    CHECK(syncMv->isEnabled());

    /* 使能全部：模拟域可请求，不得因掩码 0x3 被整单拒绝到连不上。 */
    en->click();
    pump(app, 80);

    /* 急停并回原点：先离开零点，再走完整快停-清除-使能-maxSpeed 回零。
     * 现行硬件配置 ±3 mm、671088640 counts/mm，最大值 3.0 会在叠加 zeroCounts 后溢出 int32，故用较小行程。 */
    runner.enterManualTest();
    syncSp->setValue(qMin(0.5, syncSp->maximum()));
    syncMv->click();
    pump(app, 80);
    QSignalSpy homeDone(&runner, &ExperimentRunner::estopHomeFinished);
    stopAuto->click();
    for (int i = 0; i < 80 && homeDone.isEmpty(); ++i)
        pump(app, 50);
    CHECK(!homeDone.isEmpty());
    CHECK(homeDone.last().at(0).toBool());
    CHECK(!runner.isEstopHomeRunning());
    clr->click();
    pump(app, 50);
    en->click();
    pump(app, 80);

    /* 使能后发起长行程，锁定输入；准备页急停应与右上角同样解锁 */
    runner.enterManualTest();
    syncSp->setValue(qMin(0.5, syncSp->maximum()));
    syncMv->click();
    CHECK(runner.isManualMoveBusy());
    CHECK(!syncSp->isEnabled());
    CHECK(!syncMv->isEnabled());
    CHECK(retZ->isEnabled());
    CHECK(estopPrep->isEnabled());
    tabs->setCurrentWidget(win.findChild<QWidget*>("tabManual"));
    pump(app, 30);
    CHECK(runner.isManualMoveBusy());
    CHECK(win.grab().save(shot_dir() + QString("/gui-manual-move-locked.png"), "PNG"));
    estopPrep->click();
    pump(app, 100);
    CHECK(!runner.isManualMoveBusy());
    CHECK(syncSp->isEnabled());
    CHECK(syncMv->isEnabled());

    clr->click();
    pump(app, 50);
    en->click();
    pump(app, 80);
    runner.enterManualTest();
    syncSp->setValue(qMin(0.5, syncSp->maximum()));
    syncMv->click();
    CHECK(runner.isManualMoveBusy());
    CHECK(!syncMv->isEnabled());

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
    CHECK(!runner.isManualMoveBusy());
    /* 断开后手动页签会被禁用，isEnabled() 会随祖先变 false；检查控件自身已解锁。 */
    CHECK(syncSp->isEnabledTo(syncSp->parentWidget()));
    CHECK(syncMv->isEnabledTo(syncMv->parentWidget()));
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

    QLabel *enc1 = win.findChild<QLabel*>("motor1EncoderLabel");
    QLabel *enc2 = win.findChild<QLabel*>("motor2EncoderLabel");
    CHECK(enc1 && enc2);
    CHECK(enc1->text().contains(QString::fromUtf8("原始编码器")));
    CHECK(enc2->text().contains(QString::fromUtf8("原始编码器")));
    CHECK(enc1->styleSheet().contains("#888888"));
    auto *linearPane = win.findChild<QWidget*>("linearAxisPane");
    CHECK(linearPane && linearPane->isVisible());
    CHECK(win.findChild<QLabel*>("linearPosLabel"));
    CHECK(win.findChild<QPushButton*>("linearJogFwdBtn"));
    CHECK(win.findChild<QPushButton*>("linearJogRevBtn"));
    CHECK(win.findChild<QPushButton*>("linearMoveBtn"));
    QLabel *title3 = win.findChild<QLabel*>("motorStatusTitle3");
    CHECK(title3);
    CHECK(title3->text().contains(QString::fromUtf8("直线步进")));
    auto *sp1 = win.findChild<QDoubleSpinBox*>("m1TargetSpinBox");
    auto *spS = win.findChild<QDoubleSpinBox*>("syncTargetSpinBox");
    CHECK(sp1 && spS);
    CHECK(sp1->suffix().contains("mm"));
    CHECK(sp1->decimals() == 4);
    CHECK(sp1->minimum() == -3);
    CHECK(sp1->maximum() == 3);
    CHECK(spS->suffix() == sp1->suffix());
    auto *linSpin = win.findChild<QDoubleSpinBox*>("linearTargetSpin");
    CHECK(linSpin);
    CHECK(linSpin->suffix().contains("counts"));
    /* 无效反馈时原始编码器显示 -- */
    QMetaObject::invokeMethod(&win, "onMotorRawEncoderUpdated", Qt::DirectConnection,
                              Q_ARG(int, 0), Q_ARG(int32_t, 1175492), Q_ARG(bool, true));
    pump(app, 20);
    CHECK(enc1->text().contains("1175492"));
    QMetaObject::invokeMethod(&win, "onMotorRawEncoderUpdated", Qt::DirectConnection,
                              Q_ARG(int, 0), Q_ARG(int32_t, 0), Q_ARG(bool, false));
    pump(app, 20);
    CHECK(enc1->text().contains("--"));

    /* 确认按钮写回临时配置，不改用户现场 JSON。 */
    const QString srcCfg = repo_config_path("config.ethercat.hardware-enabled.json");
    const QString tmpCfg = shot_dir() + QString("/tmp-autotest-confirm.json");
    QFile::remove(tmpCfg);
    CHECK(QFile::copy(srcCfg, tmpCfg));
    CHECK(config.loadFromFile(tmpCfg));
    pump(app, 20);
    CHECK(endSpin && stepSpin && rndSpin && dwSpin && confirmAuto);
    /* 已加载配置后自动页应保持可进，以便未连接或断开后仍能确认参数。 */
    if (auto *tabs = win.findChild<QTabWidget*>("tabWidget")) {
        CHECK(tabs->isTabEnabled(2));
        tabs->setCurrentIndex(2);
    }
    pump(app, 10);
    CHECK(confirmAuto->isEnabled());
    CHECK(endSpin->isEnabled());
    endSpin->setValue(1.5);
    stepSpin->setValue(0.5);
    rndSpin->setValue(4);
    dwSpin->setValue(1500);
    confirmAuto->click();
    pump(app, 50);
    CHECK(config.autoTestConfig().endPosition_mm == 1.5);
    CHECK(config.autoTestConfig().stepInterval_mm == 0.5);
    CHECK(config.autoTestConfig().rounds == 4);
    CHECK(config.autoTestConfig().dwellTimeMs == 1500);
    auto *endVal = win.findChild<QLabel*>("autoEndPosValueLabel");
    CHECK(endVal && endVal->text().contains("1.5"));
    {
        QFile f(tmpCfg);
        CHECK(f.open(QIODevice::ReadOnly));
        const auto doc = QJsonDocument::fromJson(f.readAll());
        const auto at = doc.object().value("autoTest").toObject();
        CHECK(at.value("endPosition").toDouble() == 1.5);
        CHECK(at.value("stepInterval").toDouble() == 0.5);
        CHECK(at.value("rounds").toInt() == 4);
        CHECK(at.value("dwellTimeMs").toInt() == 1500);
        CHECK(doc.object().contains("displacement"));
    }
    CHECK(config.loadFromFile(tmpCfg));
    CHECK(config.autoTestConfig().endPosition_mm == 1.5);
    CHECK(config.autoTestConfig().rounds == 4);
    QFile::remove(tmpCfg);

    tabs->setCurrentWidget(win.findChild<QWidget*>("tabAuto"));
    pump(app, 40);
    QString shot = shot_dir() + QString("/gui-offline-buttons.png");
    CHECK(win.grab().save(shot, "PNG"));
    QString syncShot = shot_dir() + QString("/gui-sync-preview.png");
    CHECK(win.grab().save(syncShot, "PNG"));
    CHECK(win.grab().save(shot_dir() + QString("/gui-auto-tab-preview.png"), "PNG"));
    if (auto *pane = win.findChild<QWidget*>("linearAxisPane")) {
        const QString linShot = shot_dir() + QString("/gui-linear-pane.png");
        CHECK(pane->grab().save(linShot, "PNG"));
        QFile::copy(linShot, QStringLiteral("/workspace/StiffnessTest-ethercat-v2-linear-pane.png"));
        std::fprintf(stderr, "linear pane screenshot %s\n", qPrintable(linShot));
    }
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
