#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "experiment/ConfigManager.h"
#include "experiment/DataRecorder.h"  // 包含 DataPoint 定义，用于 onDataPointRecorded 实现
#include "hal/ModbusRtuAdapter.h"
#include "devices/IMotor.h"
#include "devices/EthercatLinearAxis.h"
#include "ethercat/app_config.h"
#include "ethercat/axis_units.h"
#include <QMessageBox>
#include <QCloseEvent>
#include <QFileDialog>
#include <QChartView>
#include <QValueAxis>
#include <QHeaderView>
#include <QFileInfo>
#include <limits>
#include <cmath>
#include <QLabel>
#include <QPushButton>
#include <QList>
#include <QToolTip>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QSizePolicy>
#include <QFontMetrics>
#include <QGroupBox>
#include <QDoubleSpinBox>
#include <QDebug>
#include <QSpinBox>
#include <QSettings>
#include <QApplication>
#include <QCoreApplication>
#include <QPixmap>

// 注意：mainwindow.h 中只前向声明了 QLabel，这里需要完整定义才能 new QLabel 和调用成员函数
// （上面的 #include <QLabel>
#include <QPushButton>
#include <QToolTip>

MainWindow::MainWindow(ConfigManager *config, ModbusRtuAdapter *adapter,
                       ExperimentRunner *runner, QWidget *parent)
    : QMainWindow(parent), ui(new Ui::MainWindow),
      m_config(config), m_adapter(adapter), m_runner(runner)
{
    ui->setupUi(this);
    setWindowTitle("刚度测试控制系统");
    if (ui->serialStatusLabel) {
        ui->serialStatusLabel->clear();
        ui->serialStatusLabel->setVisible(false);
        ui->serialStatusLabel->hide();
    }
    insertCommandButtons();
    setupAutoParamPanel();
    auto addEnc = [](QGroupBox *box, const char *name) -> QLabel* {
        if (!box || !box->layout()) return nullptr;
        auto *lab = new QLabel(QString::fromUtf8("原始编码器: --"), box);
        lab->setObjectName(QString::fromUtf8(name));
        lab->setAlignment(Qt::AlignCenter);
        lab->setStyleSheet("QLabel { color: #888888; font-weight: normal; }");
        QFont f = lab->font();
        if (f.pointSize() > 0) f.setPointSize(qMax(8, f.pointSize() - 2));
        else f.setPointSize(8);
        lab->setFont(f);
        box->layout()->addWidget(lab);
        return lab;
    };
    m_encoderLabels[0] = addEnc(ui->dataM1MotorFrame, "motor1EncoderLabel");
    m_encoderLabels[1] = addEnc(ui->dataM2MotorFrame, "motor2EncoderLabel");

    // 将 logo 放在 topAreaLayout 左侧，高度自动匹配，宽度按比例自适应
    if (auto *topAreaLayout = ui->centralwidget->findChild<QVBoxLayout*>("topAreaLayout")) {
        if (auto *centralLayout = qobject_cast<QVBoxLayout*>(ui->centralwidget->layout())) {
            if (centralLayout->count() > 0 && centralLayout->itemAt(0)->layout() == topAreaLayout) {
                centralLayout->takeAt(0);

                m_logoOrigPix = QPixmap(":/new/prefix1/logo.png");
                m_logoAspect = (double)m_logoOrigPix.width() / m_logoOrigPix.height();

                m_logoLabel = new QLabel();
                m_logoLabel->setPixmap(m_logoOrigPix);
                m_logoLabel->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Ignored);
                m_logoLabel->setMinimumHeight(1);
                m_logoLabel->setStyleSheet("background: transparent; border: none;");
                m_logoLabel->installEventFilter(this);

                QWidget *container = new QWidget();
                container->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
                QHBoxLayout *topRow = new QHBoxLayout(container);
                topRow->setContentsMargins(0, 0, 0, 0);
                topRow->setSpacing(8);
                topRow->addWidget(m_logoLabel);
                topRow->addLayout(topAreaLayout);

                centralLayout->insertWidget(0, container);
            }
        }
    }

    // 设置数据监控区域的列拉伸比例（列0最小，列1-3等宽）
    QGridLayout *dataGrid = ui->dataDisplayGroup->findChild<QGridLayout*>("dataGrid");
    if (dataGrid) {
        dataGrid->setColumnStretch(0, 0);  // 通道标签列，最小宽度
        dataGrid->setColumnStretch(1, 1);  // 力传感器列
        dataGrid->setColumnStretch(2, 1);  // 位移传感器列
        dataGrid->setColumnStretch(3, 1);  // 电机状态列
    }

    // 默认全屏启动
    showMaximized();

    // 初始化 QChart
    m_f1d1Series = new QScatterSeries();
    m_f1d1Series->setName("F1-D1");
    m_f1d1Series->setMarkerSize(8);

    m_f2d2Series = new QScatterSeries();
    m_f2d2Series->setName("F2-D2");
    m_f2d2Series->setMarkerSize(8);

    m_chart1 = new QChart();
    m_chart1->addSeries(m_f1d1Series);
    m_chart1->createDefaultAxes();
    m_chart1->setTitle("F1-D1 力-位移");
    if (auto *axisX = qobject_cast<QValueAxis*>(m_chart1->axisX()))
        axisX->setTitleText(QStringLiteral("位移 (mm)"));
    if (auto *axisY = qobject_cast<QValueAxis*>(m_chart1->axisY()))
        axisY->setTitleText(QStringLiteral("力 (N)"));

    m_chart2 = new QChart();
    m_chart2->addSeries(m_f2d2Series);
    m_chart2->createDefaultAxes();
    m_chart2->setTitle("F2-D2 力-位移");
    if (auto *axisX = qobject_cast<QValueAxis*>(m_chart2->axisX()))
        axisX->setTitleText(QStringLiteral("位移 (mm)"));
    if (auto *axisY = qobject_cast<QValueAxis*>(m_chart2->axisY()))
        axisY->setTitleText(QStringLiteral("力 (N)"));

    ui->chart1View->setChart(m_chart1);
    ui->chart1View->setRenderHint(QPainter::Antialiasing);
    ui->chart2View->setChart(m_chart2);
    ui->chart2View->setRenderHint(QPainter::Antialiasing);

    // 设置左右面板的初始比例 (左:右 = 55:45)
    QList<int> sizes;
    sizes << 550 << 450;  // 总宽度1000的比例
    ui->mainSplitter->setSizes(sizes);

    // 隐藏 extraInfoTable 垂直表头（.ui 属性在 Qt 6.10 中不支持）
    ui->extraInfoTable->verticalHeader()->setVisible(false);

    // 确保水平表头可见并设置样式
    ui->extraInfoTable->horizontalHeader()->setVisible(true);
    ui->extraInfoTable->horizontalHeader()->setStretchLastSection(true);
    ui->extraInfoTable->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);

    // 设置表头标签
    QStringList headers;
    headers << "记录量名称" << "单位" << "数据";
    ui->extraInfoTable->setHorizontalHeaderLabels(headers);

    // 设置表格字体
    QFont tableFont("Microsoft YaHei", 11);
    ui->extraInfoTable->setFont(tableFont);

    // 设置表头字体
    QFont headerFont("Microsoft YaHei", 11);
    headerFont.setBold(true);
    ui->extraInfoTable->horizontalHeader()->setFont(headerFont);

    // 离线弹窗去抖定时器（300ms内多个设备掉线合并为一个弹窗）
    m_offlinePopupTimer = new QTimer(this);
    m_offlinePopupTimer->setSingleShot(true);
    connect(m_offlinePopupTimer, &QTimer::timeout, this, &MainWindow::showOfflinePopup);

    setupUiConnections();
    applyModeGuard();
    updateAutoTestLabels();
    setupUniformButtonSizes();
    setupMotorStatusLights();   // 电机每bit状态灯（参考界面1.png）
    compactLeftLayout();
    setupLinearAxisPane();
    loadTableHeader();          // 加载表头配置

    // 注册 DataPoint 以支持跨线程信号传递（QueuedConnection）
    qRegisterMetaType<DataPoint>("DataPoint");
}

MainWindow::~MainWindow() { delete ui; }

bool MainWindow::eventFilter(QObject *obj, QEvent *event)
{
    if (obj == m_logoLabel && event->type() == QEvent::Resize && !m_logoResizeGuard) {
        m_logoResizeGuard = true;
        int h = m_logoLabel->height();
        int w = qRound(h * m_logoAspect);
        m_logoLabel->setFixedWidth(w);
        m_logoLabel->setPixmap(m_logoOrigPix.scaled(w, h, Qt::KeepAspectRatio, Qt::SmoothTransformation));
        m_logoResizeGuard = false;
    }
    return QMainWindow::eventFilter(obj, event);
}

void MainWindow::closeEvent(QCloseEvent *event)
{
    /* 不再要求先回零；关窗不隐式运动。总线断开与主站释放在 Runner 析构/disconnect 中完成。 */
    if (m_runner->busConnected() || m_runner->busConnecting() || m_runner->busStopping())
        m_runner->disconnectBus();
    /* 不在关窗路径上同步 join 主站；Runner 析构会完成释放。 */
    m_adapter->stopPolling();
    m_adapter->disconnectDevice();
    event->accept();
}

// ==================== 信号槽连接 ====================

void MainWindow::setupUiConnections()
{
    // --- 状态机 ---
    connect(m_runner, &ExperimentRunner::stateChanged, this, &MainWindow::onStateChanged);
    connect(m_runner, &ExperimentRunner::zeroSetComplete, this, [this]() {
        updateInputLimits();
        applyModeGuard();
        ui->zeroStatusLabel->setText("零点: 已设置");
    });

    // --- 急停 / 回零 ---
    applyEmergencyButtonLook(ui->emergencyButton);
    applyEmergencyButtonLook(ui->prepEmergencyBtn);
    connect(ui->emergencyButton, &QPushButton::clicked, m_runner, &ExperimentRunner::emergencyStopOnly);
    connect(ui->goHomeButton, &QPushButton::clicked, m_runner, &ExperimentRunner::goHome);
    connect(m_runner, &ExperimentRunner::manualMoveBusyChanged, this, [this](bool) {
        applyManualMoveLock();
    });

    // --- 加载配置 / 连接设备 ---
    connect(ui->loadConfigButton, &QPushButton::clicked, this, &MainWindow::onLoadConfig);
    connect(ui->connectButton, &QPushButton::clicked, this, &MainWindow::onConnectDevice);
    connect(m_runner, &ExperimentRunner::busReady, this, &MainWindow::onBusReady);
    connect(m_runner, &ExperimentRunner::busFailed, this, &MainWindow::onBusFailed);
    connect(m_runner, &ExperimentRunner::busDisconnected, this, &MainWindow::onBusDisconnected);

    // --- PREP 模式 ---
    connect(ui->moveM1Btn, &QPushButton::clicked, this, [this]() {
        m_runner->moveMotor(0, ui->m1TargetSpinBox->value(), m_config->axisCommandSpeed(0));
    });
    connect(ui->moveM2Btn, &QPushButton::clicked, this, [this]() {
        m_runner->moveMotor(1, ui->m2TargetSpinBox->value(), m_config->axisCommandSpeed(1));
    });
    connect(ui->prepEmergencyBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::emergencyStopOnly);
    connect(ui->setZeroButton, &QPushButton::clicked, m_runner, &ExperimentRunner::setMotorZero);
    connect(ui->loadCellZeroBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::setLoadCellZero);
    connect(ui->dispZeroBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::zeroDisplacementSensors);

    // --- MANUAL 模式 ---
    connect(ui->syncMoveBtn, &QPushButton::clicked, this, [this]() {
        m_runner->syncMoveToPosition(ui->syncTargetSpinBox->value(), m_config->axisCommandSpeed(0));
    });
    connect(ui->captureBtn, &QPushButton::clicked, this, [this]() {
        if (!m_runner->recorder()->isRecording()) {
            QMessageBox::warning(this, "提示", "请先新建实验（设置实验名称）后再采集数据");
            return;
        }
        // 首次采集：锁死名称和单位列，表头由 DataRecorder 写入 CSV
        if (!m_extraTableLocked) {
            lockExtraInfoTable();
            m_extraTableLocked = true;
        }
        QVector<QPair<QString, QString>> extras;
        for (int row = 0; row < ui->extraInfoTable->rowCount(); ++row) {
            QString name = ui->extraInfoTable->item(row, 0) ?
                ui->extraInfoTable->item(row, 0)->text() : "";
            QString unit = ui->extraInfoTable->item(row, 1) ?
                ui->extraInfoTable->item(row, 1)->text() : "";
            QString value = ui->extraInfoTable->item(row, 2) ?
                ui->extraInfoTable->item(row, 2)->text() : "";
            if (!name.isEmpty()) {
                // 组合名称和单位作为表头：名称(单位)
                QString header = unit.isEmpty() ? name : QString("%1(%2)").arg(name, unit);
                extras.append({header, value});
            }
        }
        m_runner->manualCapture(extras);
    });
    connect(ui->saveHeaderBtn, &QPushButton::clicked, this, [this]() {
        saveTableHeader();
        QMessageBox::information(this, "提示", "表头已保存到 tableHeader.ini");
    });
    connect(ui->returnToZeroBtn, &QPushButton::clicked, this, [this]() {
        m_runner->syncMoveToPosition(0.0, m_config->axisCommandSpeed(0), true);
    });

    // --- MANUAL 模式: 停止所有电机 ---
    connect(ui->manualStopAllBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::emergencyStopOnly);

    // --- MANUAL 模式: 传感器校准（与 PREP 页相同功能） ---
    connect(ui->manualSetZeroBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::setMotorZero);
    connect(ui->manualLoadCellZeroBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::setLoadCellZero);
    connect(ui->manualDispZeroBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::zeroDisplacementSensors);

    // --- MANUAL 模式: 新建实验 ---
    connect(ui->manualNewExperimentBtn, &QPushButton::clicked, this, [this]() {
        QString desc = ui->manualExperimentNameEdit->text();
        if (desc.isEmpty()) desc = "未命名";
        m_runner->newExperiment(desc);
        clearCharts();
        ui->dataPointCountLabel->setText("数据点: 0");
        if (m_extraTableLocked) {
            unlockExtraInfoTable();
            m_extraTableLocked = false;
        }
    });

    // --- AUTO 模式 ---
    connect(ui->startAutoBtn, &QPushButton::clicked, this, [this]() {
        if (!m_runner->recorder()->isRecording()) {
            QMessageBox::warning(this, "提示", "请先新建实验（设置实验名称）后再开始测试");
            return;
        }
        m_runner->startAutoExperiment();
    });
    connect(ui->stopAutoBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::estopAndReturnToOrigin);
    if (m_autoConfirmBtn)
        connect(m_autoConfirmBtn, &QPushButton::clicked, this, &MainWindow::onConfirmAutoTestParams);
    connect(m_runner, &ExperimentRunner::estopHomePhaseChanged, this, [this](const QString &) {
        refreshAutoParamEditability();
    });
    connect(m_runner, &ExperimentRunner::estopHomeFinished, this, [this](bool, const QString &) {
        refreshAutoParamEditability();
    });

    // --- AUTO 模式: 新建实验 ---
    connect(ui->autoNewExperimentBtn, &QPushButton::clicked, this, [this]() {
        QString desc = ui->autoExperimentNameEdit->text();
        if (desc.isEmpty()) desc = "未命名";
        m_runner->newExperiment(desc);
        clearCharts();
        ui->dataPointCountLabel->setText("数据点: 0");
    });

    // --- Tab 切换保护 ---
    connect(ui->tabWidget, &QTabWidget::currentChanged, this, [this](int newIdx) {
        bool allowSwitch = true;
        QString blockReason;

        // 1. 自动实验运行中禁止切换（打断或结束后允许）
        if (m_runner->isAutoExperimentRunning()) {
            allowSwitch = false;
            blockReason = "自动实验正在运行中，禁止切换页面。请先手动打断或等待实验结束。";
        }

        if (!allowSwitch) {
            // 阻止切换，恢复到上一个有效标签
            QMessageBox::warning(this, "操作受限", blockReason);
            ui->tabWidget->blockSignals(true);
            ui->tabWidget->setCurrentIndex(m_lastValidTabIndex);
            ui->tabWidget->blockSignals(false);
            return;
        }

        // 正常切换，更新记录
        m_lastValidTabIndex = newIdx;

        // 原有进入模式逻辑
        switch (newIdx) {
        case 0:  // PREP tab
            if (m_runner->state() == ExperimentState::Ready) {
                auto r = QMessageBox::question(this, "确认返回准备模式",
                    "确定返回准备模式？将切换回独立电机控制，高级测试模式暂停。",
                    QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
                if (r == QMessageBox::Yes) {
                    m_runner->returnToPrep();
                    if (m_runner->hasEverSetZero()) {
                        ui->zeroStatusLabel->setText("零点: 已设置");
                    } else {
                        ui->zeroStatusLabel->setText("零点: 未设置");
                    }
                    updateInputLimits();
                    applyModeGuard();
                } else {
                    ui->tabWidget->setCurrentIndex(1);
                }
            }
            break;
        case 1:  // MANUAL tab
            m_runner->enterManualTest();
            updateManualZeroWarning();  // 更新保护提示
            break;
        case 2:  // AUTO tab
            m_runner->enterAutoTest();
            break;
        }
    });

    // --- 监控信号 ---
    connect(m_runner, &ExperimentRunner::motorStatusUpdated, this, &MainWindow::onMotorStatusUpdated);
    connect(m_runner, &ExperimentRunner::motorPositionUpdated, this, &MainWindow::onMotorPositionUpdated);
    connect(m_runner, &ExperimentRunner::motorRawEncoderUpdated, this, &MainWindow::onMotorRawEncoderUpdated);
    connect(m_runner, &ExperimentRunner::loadCellUpdated, this, &MainWindow::onLoadCellUpdated);
    connect(m_runner, &ExperimentRunner::displacementUpdated, this, &MainWindow::onDisplacementUpdated);
    connect(m_runner, &ExperimentRunner::overloadAlarm, this, &MainWindow::onOverloadAlarm);
    connect(m_runner, &ExperimentRunner::autoProgressUpdated, this, &MainWindow::onAutoProgressUpdated);
    connect(m_runner, &ExperimentRunner::errorOccurred, this, [this](const QString &msg) {
        // ui->messageLabel->setText(msg);  // 状态栏已隐藏
        qDebug() << "Error:" << msg;
    });

    // 设备离线/恢复
    connect(m_runner, &ExperimentRunner::deviceOffline, this, &MainWindow::onDeviceOffline);
    connect(m_runner, &ExperimentRunner::deviceOnline, this, &MainWindow::onDeviceOnline);
    connect(m_runner, &ExperimentRunner::allDevicesOnlineChanged, this, &MainWindow::onAllDevicesOnlineChanged);

    // 数据记录互斥 + 实时图表更新
    auto *rec = m_runner->recorder();
    if (rec) {
        connect(rec, &DataRecorder::recordingStarted, this, &MainWindow::onRecordingStarted, Qt::QueuedConnection);
        connect(rec, &DataRecorder::dataPointRecorded, this, &MainWindow::onDataPointRecorded, Qt::QueuedConnection);
    }
}

// ==================== 模式守卫 ====================

void MainWindow::onStateChanged(ExperimentState state)
{
    QString modeText;
    switch (state) {
    case ExperimentState::Idle:  modeText = "空闲"; break;
    case ExperimentState::Init:  modeText = "初始化中"; break;
    case ExperimentState::Prep:  modeText = "准备"; break;
    case ExperimentState::Ready: modeText = "就绪"; break;
    case ExperimentState::ManualTest: modeText = "手动测试"; break;
    case ExperimentState::AutoTest: modeText = "自动测试"; break;
    case ExperimentState::Error: modeText = "故障"; break;
    }
    // ui->modeLabel->setText("模式: " + modeText);  // 状态栏已隐藏
    qDebug() << "Mode changed to:" << modeText;

    // 状态变化时刷新保护机制；不在此处禁用连接按钮。
    updateManualZeroWarning();
    applyModeGuard();
    refreshBusControls();
}

void MainWindow::applyModeGuard()
{
    /* 总线进入 Prep 后即可进入手动页；软件设零不再作为页签锁。 */
    const bool motion = m_runner->busConnected() && m_runner->state() != ExperimentState::Idle
        && m_runner->state() != ExperimentState::Init
        && m_runner->state() != ExperimentState::Error;
    ui->tabWidget->setTabEnabled(1, motion);
    /* 已加载配置即可打开自动页，以便离线编辑并确认实验参数；运动按钮仍仅在已连接时可用。 */
    const bool configLoaded = m_config && !m_config->loadedPath().isEmpty();
    ui->tabWidget->setTabEnabled(2, motion || configLoaded);
    if (ui->startAutoBtn)
        ui->startAutoBtn->setEnabled(motion);
    if (ui->stopAutoBtn)
        ui->stopAutoBtn->setEnabled(motion);
    /* 连接按钮始终可点：由 refreshBusControls 改文案（连接/取消/断开），这里不得 setEnabled(false)。 */
    if (ui->connectButton)
        ui->connectButton->setEnabled(true);
    applyManualMoveLock();
    refreshAutoParamEditability();
    refreshLinearPane();
}

void MainWindow::applyEmergencyButtonLook(QPushButton *btn)
{
    if (!btn) return;
    btn->setText(QStringLiteral("急停"));
    btn->setToolTip(QStringLiteral("CiA402 快停（PDO 锁存 + 邮箱 SDO），不是 STO，也不是取消使能"));
    btn->setFont(QFont(QStringLiteral("Microsoft YaHei"), 11, QFont::Bold));
    btn->setMinimumSize(130, 0);
    btn->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    btn->setStyleSheet(QStringLiteral(
        "QPushButton{background-color:#dc3545;color:white;border:2px solid #a71d2a;"
        "border-radius:6px;padding:8px 16px;font-weight:bold;font-size:11pt}"
        "QPushButton:hover{background-color:#c82333}"
        "QPushButton:pressed{background-color:#bd2130}"));
}

void MainWindow::applyManualMoveLock()
{
    const bool lock = m_runner && m_runner->isManualMoveBusy()
        && m_runner->state() == ExperimentState::ManualTest;
    if (ui->syncTargetSpinBox)
        ui->syncTargetSpinBox->setEnabled(!lock);
    if (ui->syncMoveBtn)
        ui->syncMoveBtn->setEnabled(!lock);
    /* 回零与急停在锁定期间必须保持可点。 */
    if (ui->returnToZeroBtn)
        ui->returnToZeroBtn->setEnabled(true);
    if (ui->manualStopAllBtn)
        ui->manualStopAllBtn->setEnabled(true);
    if (ui->emergencyButton)
        ui->emergencyButton->setEnabled(true);
    if (ui->prepEmergencyBtn)
        ui->prepEmergencyBtn->setEnabled(true);
}

void MainWindow::updateManualZeroWarning()
{
    bool inManual = (m_runner->state() == ExperimentState::ManualTest);
    bool notAtZero = !m_runner->motorsAtZeroPosition(0.05);

    if (inManual && notAtZero) {
        QString text = "结束手动实验前请先将电机位置归零";
        // ui->messageLabel->setText(text);  // 状态栏已隐藏
        // ui->messageLabel->setStyleSheet("color: #d32f2f; font-weight: bold;");
        qDebug() << "Warning:" << text;
    } else {
        // 只有当消息是我们的保护提示时才清空，避免干扰其他正常消息
        // if (ui->messageLabel->text().contains("归零")) {
        //     ui->messageLabel->clear();
        //     ui->messageLabel->setStyleSheet("");
        // }
    }
}

void MainWindow::applySpinBoxUserRange(QDoubleSpinBox *box, double lo, double hi, const QString &unitSuffix, int decimals)
{
    if (!box) return;
    if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi)
        return;
    box->setKeyboardTracking(false);
    box->setCorrectionMode(QAbstractSpinBox::CorrectToPreviousValue);
    box->setRange(lo, hi);
    const QString u = unitSuffix.trimmed().isEmpty() ? QStringLiteral("counts") : unitSuffix.trimmed();
    box->setToolTip(QStringLiteral("输入范围按配置软限位：%1 ~ %2 %3")
                        .arg(lo, 0, 'f', decimals)
                        .arg(hi, 0, 'f', decimals)
                        .arg(u));
}

bool MainWindow::ethercatAxisUserRange(int axisIndex, double *lo, double *hi) const
{
    if (!lo || !hi || !m_config || !m_config->isEthercatProfile()) return false;
    const auto &axes = m_config->appJson().axes;
    if (axisIndex < 0 || axisIndex >= axes.size()) return false;
    const AxisJson &ax = axes[axisIndex];
    *lo = axis_soft_limit_reverse(ax);
    *hi = axis_soft_limit_forward(ax);
    return std::isfinite(*lo) && std::isfinite(*hi) && *lo <= *hi;
}

void MainWindow::updateInputLimits()
{
    /* 目标/终点/步长输入框的可输入范围必须等于配置里的软限位（与界面同一用户单位）。
       不再沿用 .ui 的 ±9999 或直线构造时的 ±100000 counts。电机1/2 各用自己那一轴；
       同步移动和自动终点用两轴交集。未加载 EtherCAT 配置时保持原回退。 */
    double lo0 = 60.0, hi0 = -60.0;
    double lo1 = 60.0, hi1 = -60.0;
    bool e0 = ethercatAxisUserRange(0, &lo0, &hi0);
    bool e1 = ethercatAxisUserRange(1, &lo1, &hi1);

    double fallbackLo = -60.0, fallbackHi = 60.0;
    if (!e0 && !e1) {
        if (m_runner && !m_runner->motors().isEmpty()) {
            fallbackHi = m_runner->motors().first()->softLimitForwardMm();
            fallbackLo = m_runner->motors().first()->softLimitReverseMm();
        }
        lo0 = lo1 = fallbackLo;
        hi0 = hi1 = fallbackHi;
        e0 = e1 = true;
    } else {
        if (!e0) { lo0 = lo1; hi0 = hi1; }
        if (!e1) { lo1 = lo0; hi1 = hi0; }
    }

    applySpinBoxUserRange(ui->m1TargetSpinBox, lo0, hi0, m_posUnitSuffix, m_posDecimals);
    applySpinBoxUserRange(ui->m2TargetSpinBox, lo1, hi1, m_posUnitSuffix, m_posDecimals);

    const double syncLo = std::max(lo0, lo1);
    const double syncHi = std::min(hi0, hi1);
    applySpinBoxUserRange(ui->syncTargetSpinBox, syncLo, syncHi, m_posUnitSuffix, m_posDecimals);
    applySpinBoxUserRange(m_autoEndPosSpin, syncLo, syncHi, m_posUnitSuffix, m_posDecimals);
    if (m_autoStepSpin) {
        const double span = std::max(std::abs(syncLo), std::abs(syncHi));
        const double stepLo = (m_posDecimals <= 0) ? 1.0 : std::pow(10.0, -m_posDecimals);
        applySpinBoxUserRange(m_autoStepSpin, stepLo, span, m_posUnitSuffix, m_posDecimals);
    }

    if (m_linearTargetSpin && m_config && m_config->hasLinearAxis()) {
        const AxisJson as = linear_as_axis(m_config->appJson().linear);
        applySpinBoxUserRange(m_linearTargetSpin,
                              axis_soft_limit_reverse(as),
                              axis_soft_limit_forward(as),
                              m_linearUnitSuffix,
                              m_linearDecimals);
    }

    qInfo().nospace()
        << "输入框软限位 m1=[" << lo0 << "," << hi0 << "] m2=[" << lo1 << "," << hi1
        << "] sync/autoEnd=[" << syncLo << "," << syncHi << "]"
        << (m_linearTargetSpin && m_config && m_config->hasLinearAxis()
                ? QStringLiteral(" linear=[%1,%2]")
                      .arg(m_linearTargetSpin->minimum(), 0, 'g', 12)
                      .arg(m_linearTargetSpin->maximum(), 0, 'g', 12)
                : QString());
}

// ==================== 监控更新 ====================

void MainWindow::onMotorStatusUpdated(int motorIndex, MotorStatus status)
{
    if (motorIndex < 0 || motorIndex > 2) return;

    auto setLed = [](QLabel *led, int mode, const QString &onColor, const QString &tip) {
        if (!led) return;
        led->setToolTip(tip);
        if (mode < 0) {
            led->setStyleSheet("QLabel { background-color: #cfd8dc; border: 1px dashed #90a4ae; border-radius: 3px; }");
        } else if (mode > 0) {
            led->setStyleSheet(QString("QLabel { background-color: %1; border: none; border-radius: 3px; }").arg(onColor));
        } else {
            led->setStyleSheet("QLabel { background-color: #555555; border: none; border-radius: 3px; }");
        }
    };

    if (m_motorTitleLabels[motorIndex]) {
        const QString name = (motorIndex == 2) ? QStringLiteral("直线步进") : QString("电机%1").arg(motorIndex + 1);
        if (!status.axisConfigured)
            m_motorTitleLabels[motorIndex]->setText(name + QStringLiteral(": 未启用"));
        else if (!status.feedbackValid)
            m_motorTitleLabels[motorIndex]->setText(name + QStringLiteral(": 反馈无效"));
        else
            m_motorTitleLabels[motorIndex]->setText(name + QStringLiteral(":"));
    }

    const QString tip = (!status.axisConfigured)
        ? QString("未在配置中启用，不显示伪造状态")
        : (!status.feedbackValid)
            ? QString("反馈无效（未连接、WKC 丢失、超时或尚未进入 OP）")
            : QString("状态字 0x%1  %2  错误码 0x%3")
                .arg(status.statusword, 4, 16, QChar('0'))
                .arg(status.ciaName)
                .arg(status.errorCode, 4, 16, QChar('0'));

    const bool show = status.axisConfigured && status.feedbackValid;
    const int unk = -1;
    auto m = [&](bool bit){ return show ? (bit ? 1 : 0) : unk; };
    setLed(m_motorStatusLeds[motorIndex][0], m(status.targetReached), "#00c853", tip);
    setLed(m_motorStatusLeds[motorIndex][1], m(status.quickStopActive), "#ff9800", tip);
    setLed(m_motorStatusLeds[motorIndex][2], m(status.running), "#2196f3", tip);
    setLed(m_motorStatusLeds[motorIndex][3], m(status.fault), "#f44336", tip);
    setLed(m_motorStatusLeds[motorIndex][4], m(status.enabled), "#00c853", tip);
    setLed(m_motorStatusLeds[motorIndex][5], m(status.switchedOn), "#2196f3", tip);
    setLed(m_motorStatusLeds[motorIndex][6], m(status.qsLatched), "#ff9800", tip);

    m_motorFault[motorIndex] = show && status.fault;
    if (motorIndex == 2) {
        m_linearEnabled = show && status.enabled;
        refreshLinearPane();
    }
    bool anyFault = m_motorFault[0] || m_motorFault[1] || m_motorFault[2];
    setSystemStatusLed(1, anyFault, "#f44336");
}

void MainWindow::onMotorRawEncoderUpdated(int motorIndex, int32_t counts, bool valid)
{
    if (motorIndex == 2) {
        if (m_linearRawLabel)
            m_linearRawLabel->setText(valid
                ? QString::fromUtf8("原始脉冲: %1").arg(counts)
                : QString::fromUtf8("原始脉冲: --"));
        return;
    }
    if (motorIndex < 0 || motorIndex > 1 || !m_encoderLabels[motorIndex]) return;
    if (!valid)
        m_encoderLabels[motorIndex]->setText(QString::fromUtf8("原始编码器: --"));
    else
        m_encoderLabels[motorIndex]->setText(QString::fromUtf8("原始编码器: %1 counts").arg(counts));
}

void MainWindow::onMotorPositionUpdated(int motorIndex, double pos_mm)
{
    if (motorIndex == 2) {
        if (m_linearPosLabel)
            m_linearPosLabel->setText(QString("%1%2").arg(pos_mm, 0, 'f', m_linearDecimals).arg(m_linearUnitSuffix));
        return;
    }
    QLabel *posLabel = (motorIndex == 0) ? ui->motor1PosLabel : ui->motor2PosLabel;
    posLabel->setText(QString("%1%2").arg(pos_mm, 0, 'f', m_posDecimals).arg(m_posUnitSuffix));

    // 手动模式下位置变化时，实时更新保护提示和 tab 锁定
    if (m_runner->state() == ExperimentState::ManualTest) {
        updateManualZeroWarning();
        applyModeGuard();  // 位置归零后允许切换
    }
}

void MainWindow::updateMotorLabel(int motorIndex)
{
    // 简化版本：只更新位置标签，不再需要组合多个标签
    Q_UNUSED(motorIndex)
}

void MainWindow::onLoadCellUpdated(double raw1, double raw2, double disp1, double disp2)
{
    ui->lcRaw1Label->setText(QString("原始: %1 mA").arg(raw1, 0, 'f', force_raw_display_decimals()));
    ui->lcRaw2Label->setText(QString("原始: %1 mA").arg(raw2, 0, 'f', force_raw_display_decimals()));
    ui->lcDisp1Label->setText(QString("%1 N").arg(disp1, 0, 'f', force_calib_display_decimals()));
    ui->lcDisp2Label->setText(QString("%1 N").arg(disp2, 0, 'f', force_calib_display_decimals()));
}

void MainWindow::onDisplacementUpdated(int sensorIndex, double value_mm)
{
    if (sensorIndex == 0)
        ui->disp1ValueLabel->setText(QString("%1 mm").arg(value_mm, 0, 'f', displacement_display_decimals()));
    else if (sensorIndex == 1)
        ui->disp2ValueLabel->setText(QString("%1 mm").arg(value_mm, 0, 'f', displacement_display_decimals()));
}

void MainWindow::onOverloadAlarm(int channel, double rawValue)
{
    showInlineError("overload", QString("⚠ 力传感器通道%1过载！%2 N")
        .arg(channel).arg(rawValue, 0, 'f', force_calib_display_decimals()));
}

void MainWindow::onAutoProgressUpdated(int round, int total, int step, int totalSteps)
{
    if (round == 0 && step == 0) {
        ui->autoProgressLabel->setText("进度: 未开始");
    } else {
        ui->autoProgressLabel->setText(
            QString("进度: Round %1/%2 | Step %3/%4")
                .arg(round).arg(total).arg(step).arg(totalSteps));
    }
}

void MainWindow::unifyButtonGroup(const QList<QPushButton*> &buttons, int minHeight, bool equalMinWidth)
{
    QList<QPushButton*> live;
    int maxW = 0;
    for (auto *b : buttons) {
        if (!b) continue;
        live.append(b);
        const QFontMetrics fm(b->font());
        maxW = qMax(maxW, fm.horizontalAdvance(b->text()) + 28);
    }
    for (auto *b : live) {
        b->setMinimumHeight(minHeight);
        if (equalMinWidth)
            b->setMinimumWidth(maxW);
    }
}

void MainWindow::setupUniformButtonSizes()
{
    const int h = 36;
    unifyButtonGroup({ui->loadConfigButton, ui->connectButton, ui->goHomeButton, ui->emergencyButton}, h, true);
    unifyButtonGroup({ui->moveM1Btn, ui->prepEmergencyBtn, ui->moveM2Btn}, h, true);
    unifyButtonGroup({ui->syncMoveBtn, ui->returnToZeroBtn, ui->manualStopAllBtn, ui->captureBtn}, h, true);
    unifyButtonGroup({ui->startAutoBtn, ui->stopAutoBtn, m_autoConfirmBtn}, h, true);

    QList<QPushButton*> hw;
    for (auto *box : {ui->prepZeroGroup, ui->manualCalibGroup}) {
        if (!box) continue;
        hw = box->findChildren<QPushButton*>(Qt::FindDirectChildrenOnly);
        unifyButtonGroup(hw, h, false);
        int cell = 0;
        for (auto *b : hw) {
            if (!b) continue;
            cell = qMax(cell, QFontMetrics(b->font()).horizontalAdvance(b->text()) + 20);
            b->setMinimumHeight(h);
        }
        if (cell > 0) {
            if (auto *grid = qobject_cast<QGridLayout*>(box->layout())) {
                const int margins = grid->contentsMargins().left() + grid->contentsMargins().right();
                box->setMinimumWidth(cell * 3 + grid->horizontalSpacing() * 2 + margins);
            }
        }
    }
}

void MainWindow::setupAutoParamPanel()
{
    auto *group = ui->autoParamGroup;
    if (!group) return;
    group->setTitle(QStringLiteral("自动实验参数"));

    QLabel *endL = ui->autoEndPosLabel;
    QLabel *endV = ui->autoEndPosValueLabel;
    QLabel *stepL = ui->autoStepLabel;
    QLabel *stepV = ui->autoStepValueLabel;
    QLabel *rndL = ui->autoRoundsLabel;
    QLabel *rndV = ui->autoRoundsValueLabel;
    QLabel *dwL = ui->autoDwellLabel;
    QLabel *dwV = ui->autoDwellValueLabel;

    if (QLayout *old = group->layout()) {
        while (old->count() > 0) {
            QLayoutItem *it = old->takeAt(0);
            delete it;
        }
        delete old;
    }

    auto *outer = new QVBoxLayout(group);
    outer->setContentsMargins(8, 8, 8, 8);
    outer->setSpacing(8);

    m_autoParamInputGroup = new QGroupBox(QStringLiteral("参数输入"), group);
    m_autoParamInputGroup->setObjectName(QStringLiteral("autoParamInputGroup"));
    auto *inGrid = new QGridLayout(m_autoParamInputGroup);
    inGrid->setContentsMargins(8, 8, 8, 8);
    inGrid->setHorizontalSpacing(12);
    inGrid->setVerticalSpacing(8);
    inGrid->setColumnStretch(1, 1);
    inGrid->setColumnStretch(3, 1);

    auto mkLabel = [&](const QString &text) {
        auto *l = new QLabel(text, m_autoParamInputGroup);
        l->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        return l;
    };
    auto mkPos = [&](const char *name) {
        auto *s = new QDoubleSpinBox(m_autoParamInputGroup);
        s->setObjectName(QString::fromUtf8(name));
        s->setDecimals(m_posDecimals);
        s->setSuffix(m_posUnitSuffix);
        s->setAlignment(Qt::AlignRight);
        s->setMinimumWidth(120);
        s->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
        return s;
    };
    m_autoEndPosSpin = mkPos("autoEndPosSpinBox");
    m_autoStepSpin = mkPos("autoStepSpinBox");
    m_autoRoundsSpin = new QSpinBox(m_autoParamInputGroup);
    m_autoRoundsSpin->setObjectName(QStringLiteral("autoRoundsSpinBox"));
    m_autoRoundsSpin->setRange(1, 1000000);
    m_autoRoundsSpin->setAlignment(Qt::AlignRight);
    m_autoRoundsSpin->setMinimumWidth(120);
    m_autoRoundsSpin->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    m_autoDwellSpin = new QSpinBox(m_autoParamInputGroup);
    m_autoDwellSpin->setObjectName(QStringLiteral("autoDwellSpinBox"));
    m_autoDwellSpin->setRange(0, 86400000);
    m_autoDwellSpin->setSuffix(QStringLiteral(" ms"));
    m_autoDwellSpin->setAlignment(Qt::AlignRight);
    m_autoDwellSpin->setMinimumWidth(120);
    m_autoDwellSpin->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);

    inGrid->addWidget(mkLabel(endL ? endL->text() : QStringLiteral("终点位置:")), 0, 0);
    inGrid->addWidget(m_autoEndPosSpin, 0, 1);
    inGrid->addWidget(mkLabel(stepL ? stepL->text() : QStringLiteral("分度值:")), 0, 2);
    inGrid->addWidget(m_autoStepSpin, 0, 3);
    inGrid->addWidget(mkLabel(rndL ? rndL->text() : QStringLiteral("测试轮数:")), 1, 0);
    inGrid->addWidget(m_autoRoundsSpin, 1, 1);
    inGrid->addWidget(mkLabel(dwL ? dwL->text() : QStringLiteral("停留时间:")), 1, 2);
    inGrid->addWidget(m_autoDwellSpin, 1, 3);

    m_autoConfirmBtn = new QPushButton(QStringLiteral("确认"), m_autoParamInputGroup);
    m_autoConfirmBtn->setObjectName(QStringLiteral("autoConfirmBtn"));
    m_autoConfirmBtn->setCursor(Qt::PointingHandCursor);
    m_autoConfirmBtn->setToolTip(QStringLiteral("校验四个参数并写回当前加载的配置文件；未点确认不会改变已生效的实验参数"));
    m_autoConfirmBtn->setStyleSheet(QStringLiteral(
        "QPushButton{color:white;background-color:#1976d2;border:none;border-radius:4px;"
        "font-weight:bold;font-size:10pt;padding:6px 16px}"
        "QPushButton:hover{background:#1565c0}"
        "QPushButton:pressed{background:#0d47a1}"
        "QPushButton:disabled{background:#90caf9}"));
    auto *btnRow = new QHBoxLayout();
    btnRow->addStretch(1);
    btnRow->addWidget(m_autoConfirmBtn);
    inGrid->addLayout(btnRow, 2, 0, 1, 4);

    m_autoParamActiveGroup = new QGroupBox(QStringLiteral("当前生效参数"), group);
    m_autoParamActiveGroup->setObjectName(QStringLiteral("autoParamActiveGroup"));
    auto *actGrid = new QGridLayout(m_autoParamActiveGroup);
    actGrid->setContentsMargins(8, 8, 8, 8);
    actGrid->setHorizontalSpacing(12);
    actGrid->setVerticalSpacing(8);
    actGrid->setColumnStretch(1, 1);
    actGrid->setColumnStretch(3, 1);
    if (endL) { endL->setParent(m_autoParamActiveGroup); actGrid->addWidget(endL, 0, 0); }
    if (endV) { endV->setParent(m_autoParamActiveGroup); actGrid->addWidget(endV, 0, 1); }
    if (stepL) { stepL->setParent(m_autoParamActiveGroup); actGrid->addWidget(stepL, 0, 2); }
    if (stepV) { stepV->setParent(m_autoParamActiveGroup); actGrid->addWidget(stepV, 0, 3); }
    if (rndL) { rndL->setParent(m_autoParamActiveGroup); actGrid->addWidget(rndL, 1, 0); }
    if (rndV) { rndV->setParent(m_autoParamActiveGroup); actGrid->addWidget(rndV, 1, 1); }
    if (dwL) { dwL->setParent(m_autoParamActiveGroup); actGrid->addWidget(dwL, 1, 2); }
    if (dwV) { dwV->setParent(m_autoParamActiveGroup); actGrid->addWidget(dwV, 1, 3); }

    outer->addWidget(m_autoParamInputGroup);
    outer->addWidget(m_autoParamActiveGroup);

    if (ui->stopAutoBtn) {
        ui->stopAutoBtn->setText(QStringLiteral("急停并回原点"));
        ui->stopAutoBtn->setToolTip(QStringLiteral(
            "先中止自动实验并对全部已启用电机急停，确认刹停后再清除快停、重新使能，"
            "以配置允许的最大速度同步回到原点。过程中可再点右上角或准备页「急停」中止回零。"));
    }
}

void MainWindow::refreshAutoParamEditability()
{
    const bool lock = m_runner && (m_runner->isAutoExperimentRunning() || m_runner->isEstopHomeRunning());
    const bool on = !lock;
    if (m_autoEndPosSpin) m_autoEndPosSpin->setEnabled(on);
    if (m_autoStepSpin) m_autoStepSpin->setEnabled(on);
    if (m_autoRoundsSpin) m_autoRoundsSpin->setEnabled(on);
    if (m_autoDwellSpin) m_autoDwellSpin->setEnabled(on);
    if (m_autoConfirmBtn) m_autoConfirmBtn->setEnabled(on);
}

void MainWindow::onConfirmAutoTestParams()
{
    if (!m_config || !m_autoEndPosSpin || !m_autoStepSpin || !m_autoRoundsSpin || !m_autoDwellSpin)
        return;
    if (m_runner && (m_runner->isAutoExperimentRunning() || m_runner->isEstopHomeRunning())) {
        QMessageBox::warning(this, QStringLiteral("提示"), QStringLiteral("自动实验或回原点进行中，不能修改参数"));
        return;
    }
    ExperimentConfig cfg;
    cfg.endPosition_mm = m_autoEndPosSpin->value();
    cfg.stepInterval_mm = m_autoStepSpin->value();
    cfg.rounds = m_autoRoundsSpin->value();
    cfg.dwellTimeMs = m_autoDwellSpin->value();
    QString err;
    if (!m_config->applyAndPersistAutoTest(cfg, &err)) {
        QMessageBox::warning(this, QStringLiteral("参数无效"), err);
        return;
    }
    updateAutoTestLabels();
}

void MainWindow::updateAutoTestLabels()
{
    const auto &cfg = m_config->autoTestConfig();
    const int dec = m_posDecimals;
    if (ui->autoEndPosValueLabel)
        ui->autoEndPosValueLabel->setText(QString("%1%2").arg(cfg.endPosition_mm, 0, 'f', dec).arg(m_posUnitSuffix));
    if (ui->autoStepValueLabel)
        ui->autoStepValueLabel->setText(QString("%1%2").arg(cfg.stepInterval_mm, 0, 'f', dec).arg(m_posUnitSuffix));
    if (ui->autoRoundsValueLabel)
        ui->autoRoundsValueLabel->setText(QString::number(cfg.rounds));
    if (ui->autoDwellValueLabel)
        ui->autoDwellValueLabel->setText(QString("%1 ms").arg(cfg.dwellTimeMs));
    if (m_autoEndPosSpin) m_autoEndPosSpin->setValue(cfg.endPosition_mm);
    if (m_autoStepSpin) m_autoStepSpin->setValue(cfg.stepInterval_mm);
    if (m_autoRoundsSpin) m_autoRoundsSpin->setValue(cfg.rounds);
    if (m_autoDwellSpin) m_autoDwellSpin->setValue(cfg.dwellTimeMs);
    if (ui->lcAlarmLabel)
        ui->lcAlarmLabel->setText(QString("报警限: 未配置（接口预留）"));
}

void MainWindow::clearCharts()
{
    m_f1d1Series->clear();
    m_f2d2Series->clear();
    m_dataPointCount = 0;
    ui->dataPointCountLabel->setText("数据点: 0");

    // 重置坐标轴到默认范围（后续添加点时会自动更新）
    if (auto *axisX = qobject_cast<QValueAxis*>(m_chart1->axisX())) {
        axisX->setRange(-1, 1);
    }
    if (auto *axisY = qobject_cast<QValueAxis*>(m_chart1->axisY())) {
        axisY->setRange(-1, 1);
    }
    if (auto *axisX = qobject_cast<QValueAxis*>(m_chart2->axisX())) {
        axisX->setRange(-1, 1);
    }
    if (auto *axisY = qobject_cast<QValueAxis*>(m_chart2->axisY())) {
        axisY->setRange(-1, 1);
    }
}

void MainWindow::onRecordingStarted(const QString &filePath)
{
    // 新实验记录开始 → 自动清理旧模式的数据和图表（实现模式互斥）
    clearCharts();
    ui->dataPointCountLabel->setText("数据点: 0");
    m_dataPointCount = 0;

    // 解锁表头，允许新实验使用新的表头配置
    if (m_extraTableLocked) {
        unlockExtraInfoTable();
        m_extraTableLocked = false;
    }

    // 可以在这里显示当前记录文件名（可选）
    // ui->messageLabel->setText("新记录已开始: " + QFileInfo(filePath).fileName());  // 状态栏已隐藏
    qDebug() << "New recording started:" << QFileInfo(filePath).fileName();
}

void MainWindow::onDataPointRecorded(const DataPoint &point)
{
    // 只绘制 F1-D1 和 F2-D2（忽略手动额外字段）
    m_f1d1Series->append(point.disp1, point.force1);
    m_f2d2Series->append(point.disp2, point.force2);

    m_dataPointCount++;
    ui->dataPointCountLabel->setText(QString("数据点: %1").arg(m_dataPointCount));

    // 实时更新坐标轴范围（带10%边界）
    updateChartRanges();
}

// 注意：updateChartRanges 的声明已添加到 mainwindow.h 的 private 部分
// 如果仍然报错，请确保完全 Clean + Rebuild（删除 build 目录中的 .obj 和 moc 文件）

void MainWindow::updateChartRanges()
{
    auto updateAxisForSeries = [](QScatterSeries *series, QChart *chart) {
        if (!series || series->count() == 0) return;

        double minX = std::numeric_limits<double>::max();
        double maxX = std::numeric_limits<double>::lowest();
        double minY = std::numeric_limits<double>::max();
        double maxY = std::numeric_limits<double>::lowest();

        for (const QPointF &p : series->points()) {
            minX = std::min(minX, p.x());
            maxX = std::max(maxX, p.x());
            minY = std::min(minY, p.y());
            maxY = std::max(maxY, p.y());
        }

        double rangeX = maxX - minX;
        double rangeY = maxY - minY;
        double paddingX = rangeX * 0.10;
        double paddingY = rangeY * 0.10;

        // 至少留一点空间
        if (paddingX < 0.1) paddingX = 0.1;
        if (paddingY < 0.1) paddingY = 0.1;

        if (auto *axisX = qobject_cast<QValueAxis*>(chart->axisX())) {
            axisX->setRange(minX - paddingX, maxX + paddingX);
        }
        if (auto *axisY = qobject_cast<QValueAxis*>(chart->axisY())) {
            axisY->setRange(minY - paddingY, maxY + paddingY);
        }
    };

    updateAxisForSeries(m_f1d1Series, m_chart1);
    updateAxisForSeries(m_f2d2Series, m_chart2);
}

void MainWindow::lockExtraInfoTable()
{
    for (int row = 0; row < ui->extraInfoTable->rowCount(); ++row) {
        for (int col = 0; col <= 1; ++col) {
            QTableWidgetItem *item = ui->extraInfoTable->item(row, col);
            if (!item) {
                item = new QTableWidgetItem("");
                ui->extraInfoTable->setItem(row, col, item);
            }
            item->setFlags(item->flags() & ~Qt::ItemIsEditable);
        }
    }
    // 锁定表头后禁用保存按钮
    ui->saveHeaderBtn->setEnabled(false);
}

void MainWindow::unlockExtraInfoTable()
{
    for (int row = 0; row < ui->extraInfoTable->rowCount(); ++row) {
        for (int col = 0; col <= 1; ++col) {
            QTableWidgetItem *item = ui->extraInfoTable->item(row, col);
            if (item)
                item->setFlags(item->flags() | Qt::ItemIsEditable);
        }
    }
    // 解锁表头后启用保存按钮
    ui->saveHeaderBtn->setEnabled(true);
}

// ==================== 电机+系统状态位指示灯（方框样式） ====================

void MainWindow::compactLeftLayout()
{
    /* 只压缩数据监控区，避免改准备/手动页硬件调试分组样式导致按钮重叠。 */
    if (ui->dataDisplayGroup) {
        ui->dataDisplayGroup->setStyleSheet(QStringLiteral(
            "QGroupBox{font-weight:bold;border:1px solid #ccc;border-radius:4px;"
            "margin-top:4px;padding-top:4px}"
            "QGroupBox::title{subcontrol-origin:margin;left:8px;padding:0 4px}"));
        for (auto *box : ui->dataDisplayGroup->findChildren<QGroupBox*>()) {
            box->setStyleSheet(QStringLiteral(
                "QGroupBox{font-weight:bold;border:1px solid #ccc;border-radius:4px;"
                "margin-top:4px;padding-top:4px}"
                "QGroupBox::title{subcontrol-origin:margin;left:8px;padding:0 4px}"));
        }
        for (auto *lab : ui->dataDisplayGroup->findChildren<QLabel*>()) {
            QFont f = lab->font();
            if (f.pointSize() >= 12) {
                f.setPointSize(10);
                lab->setFont(f);
            }
        }
        if (auto *lay = ui->dataDisplayGroup->layout())
            lay->setContentsMargins(6, 4, 6, 4);
    }
    /* 插入直线步进后，手动页在矮窗口里会被压扁；硬件调试分组不得缩到两行按钮重叠。 */
    for (auto *box : {ui->prepZeroGroup, ui->manualCalibGroup}) {
        if (!box) continue;
        box->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
        if (auto *lay = box->layout()) {
            lay->setContentsMargins(6, 6, 6, 6);
            lay->setSpacing(6);
        }
    }
    if (auto *lay = ui->manualLayout) {
        lay->setContentsMargins(6, 4, 6, 4);
        lay->setSpacing(4);
    }
    if (auto *lay = ui->prepLayout) {
        lay->setContentsMargins(6, 4, 6, 4);
        lay->setSpacing(4);
    }
}

void MainWindow::setupLinearAxisPane()
{
    m_linearPane = new QGroupBox(QStringLiteral("直线步进"), ui->leftPanel);
    m_linearPane->setObjectName(QStringLiteral("linearAxisPane"));
    m_linearPane->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
    m_linearPane->setStyleSheet(QStringLiteral(
        "QGroupBox#linearAxisPane{font-weight:bold;border:1px solid #ccc;border-radius:4px;"
        "margin-top:4px;padding-top:4px}"
        "QGroupBox#linearAxisPane::title{subcontrol-origin:margin;left:8px;padding:0 4px}"));
    auto *lay = new QVBoxLayout(m_linearPane);
    lay->setContentsMargins(6, 4, 6, 4);
    lay->setSpacing(3);

    auto *posRow = new QHBoxLayout();
    posRow->setSpacing(8);
    m_linearPosLabel = new QLabel(QStringLiteral("0 counts"), m_linearPane);
    m_linearPosLabel->setObjectName(QStringLiteral("linearPosLabel"));
    QFont pf = m_linearPosLabel->font();
    pf.setPointSize(10);
    pf.setBold(true);
    m_linearPosLabel->setFont(pf);
    m_linearRawLabel = new QLabel(QStringLiteral("原始脉冲: --"), m_linearPane);
    m_linearRawLabel->setStyleSheet(QStringLiteral("color:#888888; font-weight:normal; font-size:8pt;"));
    posRow->addWidget(m_linearPosLabel);
    posRow->addWidget(m_linearRawLabel, 1);
    lay->addLayout(posRow);

    auto *tgtRow = new QHBoxLayout();
    tgtRow->setSpacing(6);
    auto *tgtLab = new QLabel(QStringLiteral("目标位置"), m_linearPane);
    m_linearTargetSpin = new QDoubleSpinBox(m_linearPane);
    m_linearTargetSpin->setObjectName(QStringLiteral("linearTargetSpin"));
    m_linearTargetSpin->setDecimals(0);
    m_linearTargetSpin->setKeyboardTracking(false);
    m_linearTargetSpin->setCorrectionMode(QAbstractSpinBox::CorrectToPreviousValue);
    m_linearTargetSpin->setRange(-100000, 100000);
    m_linearTargetSpin->setSuffix(QStringLiteral(" counts"));
    m_linearMoveBtn = new QPushButton(QStringLiteral("移动"), m_linearPane);
    m_linearMoveBtn->setObjectName(QStringLiteral("linearMoveBtn"));
    m_linearMoveBtn->setMinimumHeight(26);
    tgtRow->addWidget(tgtLab);
    tgtRow->addWidget(m_linearTargetSpin, 1);
    tgtRow->addWidget(m_linearMoveBtn);
    lay->addLayout(tgtRow);

    auto *jogRow = new QHBoxLayout();
    jogRow->setSpacing(6);
    m_linearJogRevBtn = new QPushButton(QStringLiteral("JOG 反"), m_linearPane);
    m_linearJogFwdBtn = new QPushButton(QStringLiteral("JOG 正"), m_linearPane);
    m_linearJogRevBtn->setObjectName(QStringLiteral("linearJogRevBtn"));
    m_linearJogFwdBtn->setObjectName(QStringLiteral("linearJogFwdBtn"));
    m_linearJogRevBtn->setMinimumHeight(26);
    m_linearJogFwdBtn->setMinimumHeight(26);
    m_linearJogRevBtn->setToolTip(QStringLiteral("按住连续点动（PV），松开 Halt 并保持使能"));
    m_linearJogFwdBtn->setToolTip(QStringLiteral("按住连续点动（PV），松开 Halt 并保持使能"));
    jogRow->addWidget(m_linearJogRevBtn);
    jogRow->addWidget(m_linearJogFwdBtn);
    lay->addLayout(jogRow);

    auto *enRow = new QHBoxLayout();
    enRow->setSpacing(6);
    m_linearEnableBtn = new QPushButton(QStringLiteral("使能"), m_linearPane);
    m_linearDisableBtn = new QPushButton(QStringLiteral("取消使能"), m_linearPane);
    m_linearZeroBtn = new QPushButton(QStringLiteral("设零点"), m_linearPane);
    for (auto *b : {m_linearEnableBtn, m_linearDisableBtn, m_linearZeroBtn})
        b->setMinimumHeight(26);
    enRow->addWidget(m_linearEnableBtn);
    enRow->addWidget(m_linearDisableBtn);
    enRow->addWidget(m_linearZeroBtn);
    lay->addLayout(enRow);

    connect(m_linearMoveBtn, &QPushButton::clicked, this, [this]() {
        if (!m_runner || !m_runner->linearAxis() || !m_linearTargetSpin) return;
        m_runner->linearAxis()->moveToPosition(m_linearTargetSpin->value(), 0, false);
    });
    connect(m_linearJogFwdBtn, &QPushButton::pressed, this, [this]() {
        if (m_runner && m_runner->linearAxis()) m_runner->linearAxis()->startJog(+1);
    });
    connect(m_linearJogFwdBtn, &QPushButton::released, this, [this]() {
        if (m_runner && m_runner->linearAxis()) m_runner->linearAxis()->stopJog();
    });
    connect(m_linearJogRevBtn, &QPushButton::pressed, this, [this]() {
        if (m_runner && m_runner->linearAxis()) m_runner->linearAxis()->startJog(-1);
    });
    connect(m_linearJogRevBtn, &QPushButton::released, this, [this]() {
        if (m_runner && m_runner->linearAxis()) m_runner->linearAxis()->stopJog();
    });
    connect(m_linearEnableBtn, &QPushButton::clicked, this, [this]() {
        if (m_runner && m_runner->linearAxis()) m_runner->linearAxis()->requestEnable();
    });
    connect(m_linearDisableBtn, &QPushButton::clicked, this, [this]() {
        if (m_runner && m_runner->linearAxis()) m_runner->linearAxis()->requestDisable();
    });
    connect(m_linearZeroBtn, &QPushButton::clicked, this, [this]() {
        if (m_runner) m_runner->setLinearZero();
    });

    if (auto *left = ui->leftPanel->findChild<QVBoxLayout*>("leftPanelLayout")) {
        int tabIndex = left->indexOf(ui->tabWidget);
        if (tabIndex < 0) tabIndex = left->count();
        left->insertWidget(tabIndex, m_linearPane);
    } else if (ui->leftPanelLayout) {
        /* generated name may be a member */
    }
    if (ui->leftPanelLayout && m_linearPane->parent() && ui->leftPanelLayout->indexOf(m_linearPane) < 0) {
        int tabIndex = ui->leftPanelLayout->indexOf(ui->tabWidget);
        if (tabIndex < 0) tabIndex = ui->leftPanelLayout->count();
        ui->leftPanelLayout->insertWidget(tabIndex, m_linearPane);
    }
    if (ui->leftPanelLayout) {
        if (ui->dataDisplayGroup)
            ui->leftPanelLayout->setStretch(ui->leftPanelLayout->indexOf(ui->dataDisplayGroup), 0);
        if (m_linearPane)
            ui->leftPanelLayout->setStretch(ui->leftPanelLayout->indexOf(m_linearPane), 0);
        if (ui->tabWidget)
            ui->leftPanelLayout->setStretch(ui->leftPanelLayout->indexOf(ui->tabWidget), 1);
    }
    applyLinearUnits();
    refreshLinearPane();
}

void MainWindow::refreshLinearPane()
{
    const bool have = m_config && m_config->hasLinearAxis();
    const bool enabledCfg = have && m_config->appJson().linear.enabled;
    const bool connected = m_runner && m_runner->busConnected();
    const bool allowMotionCfg = enabledCfg && m_config->appJson().linear.allow_motion;
    const bool allow = allowMotionCfg && connected;
    if (m_linearPane)
        m_linearPane->setVisible(true);
    const bool motionOk = allow && m_linearEnabled;
    if (m_linearMoveBtn) m_linearMoveBtn->setEnabled(motionOk);
    /* 加载配置后即可按软限位改目标数字；移动/点动仍要连接且使能。 */
    if (m_linearTargetSpin) m_linearTargetSpin->setEnabled(allowMotionCfg);
    if (m_linearJogFwdBtn) m_linearJogFwdBtn->setEnabled(motionOk);
    if (m_linearJogRevBtn) m_linearJogRevBtn->setEnabled(motionOk);
    if (m_linearEnableBtn) m_linearEnableBtn->setEnabled(allow);
    if (m_linearDisableBtn) m_linearDisableBtn->setEnabled(connected && enabledCfg);
    if (m_linearZeroBtn) m_linearZeroBtn->setEnabled(connected && enabledCfg);
}

void MainWindow::setupMotorStatusLights()
{
    const QStringList bitNames = {
        "到位", "驱动快停", "运行中", "故障", "使能", "已接通", "软件快停锁存"
    };

    // 动态创建容器（不在 .ui 中，避免 Designer 误删）
    QWidget *container = new QWidget();
    container->setObjectName("statusLightsContainer");
    container->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
    container->setStyleSheet("QWidget#statusLightsContainer{background:#f8f8f8;border:1px solid #e0e0e0;border-radius:3px}");
    QVBoxLayout *containerLayout = new QVBoxLayout(container);
    containerLayout->setContentsMargins(6, 3, 6, 3);
    containerLayout->setSpacing(2);

    // 插入到 dataDisplayLayout 末尾
    QVBoxLayout *dataLayout = qobject_cast<QVBoxLayout*>(ui->dataDisplayGroup->layout());
    if (dataLayout)
        dataLayout->addWidget(container);

    // 标题
    QLabel *sectionTitle = new QLabel("状态指示灯");
    sectionTitle->setStyleSheet("font-weight:bold; font-size:10pt; padding:0;");
    containerLayout->addWidget(sectionTitle);

    // 用 em 单位（字体高度）作为灯尺寸基准，不受 DPI 影响
    const int ledSizeEm = fontMetrics().height();
    const int ledSize = qMax(ledSizeEm - 2, 14);

    // 两路伺服 + 直线步进
    const QStringList titles = {QStringLiteral("电机1:"), QStringLiteral("电机2:"), QStringLiteral("直线步进:")};
    const int titleW = fontMetrics().horizontalAdvance(QStringLiteral("直线步进: 反馈无效")) + 8;
    for (int m = 0; m < 3; ++m) {
        QHBoxLayout *row = new QHBoxLayout();
        row->setSpacing(4);

        QLabel *title = new QLabel(titles[m]);
        title->setObjectName(QString("motorStatusTitle%1").arg(m + 1));
        title->setStyleSheet("font-weight:bold; font-size:9pt;");
        title->setMinimumWidth(titleW);
        title->setMaximumWidth(titleW + 12);
        m_motorTitleLabels[m] = title;
        row->addWidget(title);

        for (int b = 0; b < 7; ++b) {
            QLabel *led = new QLabel();
            led->setObjectName(QString("statusLed_m%1_b%2").arg(m).arg(b));
            led->setFixedSize(ledSize, ledSize);
            led->setStyleSheet(
                "QLabel { background-color: #cfd8dc; border: 1px dashed #90a4ae; border-radius: 3px; }"
            );
            m_motorStatusLeds[m][b] = led;

            QLabel *nameLabel = new QLabel(bitNames[b]);
            nameLabel->setStyleSheet("border: none; background: transparent; font-size:8pt;");
            nameLabel->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);

            row->addWidget(led);
            row->addWidget(nameLabel);
        }
        row->addStretch(1);
        containerLayout->addLayout(row);
    }

    // 系统状态行
    QHBoxLayout *sysRow = new QHBoxLayout();
    sysRow->setSpacing(6);

    QLabel *sysTitle = new QLabel("系统:");
    sysTitle->setStyleSheet("font-weight:bold;");
    sysTitle->setMinimumWidth(fontMetrics().horizontalAdvance("电机1:") + 4);
    sysTitle->setMaximumWidth(fontMetrics().horizontalAdvance("电机1:") + 16);
    sysRow->addWidget(sysTitle);

    const QStringList sysBitNames = {"通信", "报警"};
    for (int i = 0; i < 2; ++i) {
        QLabel *sled = new QLabel();
        sled->setFixedSize(ledSize, ledSize);
        sled->setStyleSheet(
            "QLabel { background-color: #555555; border: none; border-radius: 3px; }"
        );
        m_systemStatusLeds[i] = sled;

        QLabel *sname = new QLabel(sysBitNames[i]);
        sname->setStyleSheet("border: none; background: transparent;");

        sysRow->addWidget(sled);
        sysRow->addWidget(sname);
    }

    m_errorLabel = new QLabel();
    m_errorLabel->setWordWrap(true);
    m_errorLabel->setMinimumHeight(ledSize);
    m_errorLabel->setStyleSheet(
        "color:transparent;background:#fafafa;border:1px solid #e0e0e0;"
        "border-radius:3px;padding:2px 6px;");
    sysRow->addWidget(m_errorLabel, 1);
    containerLayout->addLayout(sysRow);
}

// ==================== 手动加载配置 / 连接设备 ====================

void MainWindow::onLoadConfig()
{
    if (m_runner->busConnected() || m_runner->busConnecting() || m_runner->busStopping()) {
        QMessageBox::information(this, "提示", "请先断开总线再加载配置");
        return;
    }
    QString filePath = QFileDialog::getOpenFileName(
        this, "选择配置文件", ".", "JSON 文件 (*.json);;所有文件 (*)");
    if (filePath.isEmpty()) return;

    if (!m_config->loadFromFile(filePath)) {
        showInlineError("config", "配置加载失败：" + m_config->lastError());
        return;
    }
    if (ui->serialStatusLabel) {
        ui->serialStatusLabel->clear();
        ui->serialStatusLabel->hide();
    }
    qDebug() << "Config loaded:" << filePath;
    applyEthercatUnits();
    updateAutoTestLabels();
    resetStatusLights();
    refreshBusControls();
    applyModeGuard();
}

void MainWindow::applyEthercatUnits()
{
    m_posUnitSuffix = " mm";
    m_posDecimals = 4;
    if (m_config && m_config->isEthercatProfile()) {
        bool any = false;
        for (const auto& ax : m_config->appJson().axes) {
            if (!ax.enabled) continue;
            m_posUnitSuffix = axis_unit_suffix(ax);
            m_posDecimals = axis_display_decimals(ax);
            any = true;
            break;
        }
        if (!any && !m_config->appJson().axes.isEmpty()) {
            const auto& ax = m_config->appJson().axes.first();
            m_posUnitSuffix = axis_unit_suffix(ax);
            m_posDecimals = axis_display_decimals(ax);
        }
    }
    ui->m1TargetSpinBox->setSuffix(m_posUnitSuffix);
    ui->m2TargetSpinBox->setSuffix(m_posUnitSuffix);
    ui->syncTargetSpinBox->setSuffix(m_posUnitSuffix);
    ui->m1TargetSpinBox->setDecimals(m_posDecimals);
    ui->m2TargetSpinBox->setDecimals(m_posDecimals);
    ui->syncTargetSpinBox->setDecimals(m_posDecimals);
    const double step = (m_posDecimals <= 0) ? 1.0 : std::pow(10.0, -m_posDecimals);
    ui->m1TargetSpinBox->setSingleStep(step);
    ui->m2TargetSpinBox->setSingleStep(step);
    ui->syncTargetSpinBox->setSingleStep(step);
    if (m_autoEndPosSpin) {
        m_autoEndPosSpin->setSuffix(m_posUnitSuffix);
        m_autoEndPosSpin->setDecimals(m_posDecimals);
        m_autoEndPosSpin->setSingleStep(step);
    }
    if (m_autoStepSpin) {
        m_autoStepSpin->setSuffix(m_posUnitSuffix);
        m_autoStepSpin->setDecimals(m_posDecimals);
        m_autoStepSpin->setSingleStep(step);
    }
    updateInputLimits();
    updateAutoTestLabels();
    if (ui->motor1PosLabel)
        ui->motor1PosLabel->setText(QString("%1%2").arg(0.0, 0, 'f', m_posDecimals).arg(m_posUnitSuffix));
    if (ui->motor2PosLabel)
        ui->motor2PosLabel->setText(QString("%1%2").arg(0.0, 0, 'f', m_posDecimals).arg(m_posUnitSuffix));
    applyLinearUnits();
}

void MainWindow::applyLinearUnits()
{
    m_linearUnitSuffix = QStringLiteral(" counts");
    m_linearDecimals = 0;
    m_linearAllowMotion = false;
    if (m_config && m_config->hasLinearAxis()) {
        const AxisJson as = linear_as_axis(m_config->appJson().linear);
        m_linearUnitSuffix = axis_unit_suffix(as);
        m_linearDecimals = axis_display_decimals(as);
        m_linearAllowMotion = m_config->appJson().linear.allow_motion;
    }
    if (m_linearTargetSpin) {
        m_linearTargetSpin->setSuffix(m_linearUnitSuffix);
        m_linearTargetSpin->setDecimals(m_linearDecimals);
        const double step = (m_linearDecimals <= 0) ? 1.0 : std::pow(10.0, -m_linearDecimals);
        m_linearTargetSpin->setSingleStep(step);
    }
    if (m_linearPosLabel)
        m_linearPosLabel->setText(QString("%1%2").arg(0.0, 0, 'f', m_linearDecimals).arg(m_linearUnitSuffix));
    if (m_config && m_config->isEthercatProfile())
        updateInputLimits();
    refreshLinearPane();
}

void MainWindow::addEnableButtonsToZeroRow(QPushButton *zeroBtn, const QString &enableName, const QString &disableName, const QString &clearName)
{
    if (!zeroBtn) return;
    QWidget *parent = zeroBtn->parentWidget();
    if (!parent) return;
    if (auto *box = qobject_cast<QGroupBox*>(parent))
        box->setTitle(QStringLiteral("硬件调试"));

    QPushButton *forceZero = nullptr;
    QPushButton *dispZero = nullptr;
    if (QLayout *old = parent->layout()) {
        for (int i = 0; i < old->count(); ++i) {
            QLayoutItem *item = old->itemAt(i);
            auto *w = item ? qobject_cast<QPushButton*>(item->widget()) : nullptr;
            if (!w || w == zeroBtn) continue;
            const QString n = w->objectName();
            if (n.contains(QStringLiteral("loadCell"), Qt::CaseInsensitive)
                || w->text().contains(QStringLiteral("力传感器")))
                forceZero = w;
            else if (n.contains(QStringLiteral("Disp"), Qt::CaseInsensitive)
                     || n.contains(QStringLiteral("disp"))
                     || w->text().contains(QStringLiteral("位移")))
                dispZero = w;
        }
        while (old->count() > 0) {
            QLayoutItem *it = old->takeAt(0);
            delete it;
        }
        delete old;
    }

    auto *en = new QPushButton(QStringLiteral("使能全部电机"), parent);
    auto *dis = new QPushButton(QStringLiteral("取消使能全部电机"), parent);
    auto *clr = new QPushButton(QStringLiteral("解除快停"), parent);
    en->setObjectName(enableName);
    dis->setObjectName(disableName);
    clr->setObjectName(clearName);
    en->setToolTip(QStringLiteral("对已连接且配置启用的全部电机请求 CiA402 Operation Enabled，不自动运动"));
    dis->setToolTip(QStringLiteral("对已连接且配置启用的全部电机执行 CiA402 Shutdown/取消使能"));
    clr->setToolTip(QStringLiteral("解除软件快停锁存并对齐当前位置，不自动再使能"));

    const bool compact = parent->objectName() == QStringLiteral("manualCalibGroup");
    auto relax = [](QPushButton *b) {
        if (!b) return;
        b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
        b->setMinimumWidth(0);
        b->setMinimumHeight(0);
        QFont f = b->font();
        f.setPointSize(10);
        f.setBold(true);
        b->setFont(f);
    };
    relax(en); relax(dis); relax(clr);
    relax(zeroBtn); relax(forceZero); relax(dispZero);

    auto *grid = new QGridLayout(parent);
    grid->setObjectName(compact ? QStringLiteral("manualCalibGrid") : QStringLiteral("prepZeroGrid"));
    if (compact) {
        grid->setContentsMargins(8, 4, 8, 4);
        grid->setHorizontalSpacing(8);
        grid->setVerticalSpacing(6);
    } else {
        grid->setContentsMargins(12, 8, 12, 8);
        grid->setHorizontalSpacing(8);
        grid->setVerticalSpacing(8);
    }
    grid->setAlignment(Qt::AlignTop);
    for (int c = 0; c < 3; ++c)
        grid->setColumnStretch(c, 1);
    grid->setRowStretch(0, 0);
    grid->setRowStretch(1, 0);
    grid->setRowStretch(2, 1);
    grid->addWidget(en, 0, 0);
    grid->addWidget(dis, 0, 1);
    grid->addWidget(clr, 0, 2);
    grid->addWidget(zeroBtn, 1, 0);
    if (forceZero) grid->addWidget(forceZero, 1, 1);
    if (dispZero) grid->addWidget(dispZero, 1, 2);

    /* 按当前字体预留下限，窄窗口也不裁切按钮文字。 */
    int cell = 0;
    const QList<QPushButton*> all{en, dis, clr, zeroBtn, forceZero, dispZero};
    for (auto *b : all) {
        if (!b) continue;
        const QFontMetrics fm(b->font());
        cell = qMax(cell, fm.horizontalAdvance(b->text()) + 20);
    }
    const int margins = grid->contentsMargins().left() + grid->contentsMargins().right();
    const int need = cell * 3 + grid->horizontalSpacing() * 2 + margins;
    parent->setMinimumWidth(need);
    int inherited = need;
    for (QWidget *w = parent->parentWidget(); w; w = w->parentWidget()) {
        inherited += 24;
        w->setMinimumWidth(qMax(w->minimumWidth(), inherited));
        if (w == this) break;
    }

    m_enableAllButtons.append(en);
    m_disableAllButtons.append(dis);
    m_clearQsButtons.append(clr);
    connect(en, &QPushButton::clicked, this, &MainWindow::onRequestEnable);
    connect(dis, &QPushButton::clicked, this, &MainWindow::onRequestDisable);
    connect(clr, &QPushButton::clicked, this, [this]() { if (m_runner) m_runner->clearQuickStop(-1); });
}

void MainWindow::insertCommandButtons()
{
    /* 连接按钮本身承担连接/取消/断开，不再另插「断开总线」，也不把使能放在顶栏以免找不到。 */
    ui->connectButton->setEnabled(true);
    ui->connectButton->setToolTip("空闲时连接，连接中取消，已连接时断开。此按钮不会被禁用。");
    addEnableButtonsToZeroRow(ui->setZeroButton, "enableAllMotorsButton", "disableAllMotorsButton", "clearQuickStopButton");
    addEnableButtonsToZeroRow(ui->manualSetZeroBtn, "enableAllMotorsButtonManual", "disableAllMotorsButtonManual", "clearQuickStopButtonManual");
    refreshBusControls();
}

void MainWindow::setBusUi(const QString &text, bool connected, bool busy)
{
    Q_UNUSED(text);
    Q_UNUSED(connected);
    Q_UNUSED(busy);
    refreshBusControls();
}

void MainWindow::refreshBusControls()
{
    /* t25u：连接按钮始终 enabled。只有加载配置在连接/运行/清理时变灰。 */
    ui->connectButton->setEnabled(true);
    const bool stopping = m_runner && m_runner->busStopping();
    const bool connecting = m_runner && m_runner->busConnecting();
    const bool connected = m_runner && m_runner->busConnected();
    m_connected = connected && !stopping;
    if (stopping) {
        ui->connectButton->setText("正在断开");
        ui->connectionStatusLabel->setText("正在断开");
        ui->connectionStatusLabel->setStyleSheet(
            "color: #856404; padding: 2px 6px; border: 1px solid #ffc107; border-radius: 3px;");
    } else if (connecting) {
        ui->connectButton->setText("取消连接");
        ui->connectionStatusLabel->setText("连接中");
        ui->connectionStatusLabel->setStyleSheet(
            "color: #856404; padding: 2px 6px; border: 1px solid #ffc107; border-radius: 3px;");
    } else if (connected) {
        ui->connectButton->setText("断开连接");
        ui->connectionStatusLabel->setText("已连接");
        ui->connectionStatusLabel->setStyleSheet(
            "color: #28a745; padding: 2px 6px; border: 1px solid #28a745; border-radius: 3px;");
    } else {
        ui->connectButton->setText("连接设备");
        ui->connectionStatusLabel->setText("未连接");
        ui->connectionStatusLabel->setStyleSheet(
            "color: #dc3545; padding: 2px 6px; border: 1px solid #dc3545; border-radius: 3px;");
        resetStatusLights();
    }
    ui->loadConfigButton->setEnabled(!connected && !connecting && !stopping);
    const bool canCia = connected && !stopping && !connecting;
    for (auto *b : m_enableAllButtons) if (b) b->setEnabled(canCia);
    for (auto *b : m_disableAllButtons) if (b) b->setEnabled(canCia);
    for (auto *b : m_clearQsButtons) if (b) b->setEnabled(canCia);
}

void MainWindow::resetStatusLights()
{
    MotorStatus blank;
    blank.axisConfigured = true;
    blank.feedbackValid = false;
    onMotorStatusUpdated(0, blank);
    MotorStatus axis1;
    axis1.axisConfigured = false;
    axis1.feedbackValid = false;
    if (m_config && m_config->isEthercatProfile()) {
        const auto& axes = m_config->appJson().axes;
        blank.axisConfigured = (axes.size() > 0 && axes[0].enabled);
        onMotorStatusUpdated(0, blank);
        axis1.axisConfigured = (axes.size() > 1 && axes[1].enabled);
    }
    onMotorStatusUpdated(1, axis1);
    MotorStatus lin;
    lin.axisConfigured = m_config && m_config->hasLinearAxis() && m_config->appJson().linear.enabled;
    lin.feedbackValid = false;
    onMotorStatusUpdated(2, lin);
}

void MainWindow::onConnectDevice()
{
    if (!m_runner) return;
    if (m_runner->busStopping()) {
        /* 正在断开：幂等，不重入、不新建会话。 */
        refreshBusControls();
        return;
    }
    if (m_runner->busConnecting()) {
        m_runner->cancelConnect();
        refreshBusControls();
        return;
    }
    if (m_runner->busConnected()) {
        m_runner->disconnectBus();
        refreshBusControls();
        return;
    }
    if (!m_config->isEthercatProfile()) {
        showInlineError("connect", "请先加载 EtherCAT 配置");
        return;
    }
    clearInlineError("connect");
    if (!m_runner->connectBus(m_adapter)) {
        showInlineError("connect", "连接失败：" + m_runner->lastInitError());
    }
    refreshBusControls();
}

void MainWindow::onDisconnectBus()
{
    if (m_runner) m_runner->disconnectBus();
    refreshBusControls();
}

void MainWindow::onRequestEnable() { if (m_runner) m_runner->requestEnable(-1); }
void MainWindow::onRequestDisable() { if (m_runner) m_runner->requestDisable(-1); }

void MainWindow::onBusReady()
{
    refreshBusControls();
    applyEthercatUnits();
    updateInputLimits();
    applyModeGuard();
    clearInlineError("connect");
    if (m_runner && m_runner->isZeroSet())
        ui->zeroStatusLabel->setText("零点: 已设置");
}

void MainWindow::onBusFailed(const QString &msg)
{
    refreshBusControls();
    showInlineError("connect", "连接失败：" + msg);
    applyModeGuard();
}

void MainWindow::onBusDisconnected()
{
    refreshBusControls();
    applyModeGuard();
}

void MainWindow::saveTableHeader()
{
    QString iniPath = QCoreApplication::applicationDirPath() + "/tableHeader.ini";
    QSettings settings(iniPath, QSettings::IniFormat);

    settings.beginWriteArray("ExtraFields");
    int validRows = 0;
    for (int row = 0; row < qMin(ui->extraInfoTable->rowCount(), 7); ++row) {
        QString name = ui->extraInfoTable->item(row, 0) ?
            ui->extraInfoTable->item(row, 0)->text().trimmed() : "";
        QString unit = ui->extraInfoTable->item(row, 1) ?
            ui->extraInfoTable->item(row, 1)->text().trimmed() : "";

        // 只保存非空的记录量名称（最多7个）
        if (!name.isEmpty() && validRows < 7) {
            settings.setArrayIndex(validRows);
            settings.setValue("name", name);
            settings.setValue("unit", unit);
            validRows++;
        }
    }
    settings.endArray();

    qDebug() << "Table header saved to" << iniPath << "with" << validRows << "entries (max 7)";
}

void MainWindow::loadTableHeader()
{
    QString iniPath = QCoreApplication::applicationDirPath() + "/tableHeader.ini";
    QSettings settings(iniPath, QSettings::IniFormat);

    int size = settings.beginReadArray("ExtraFields");

    // 如果文件不存在或为空，创建默认表头
    if (size == 0) {
        settings.endArray();

        // 创建默认表头
        settings.beginWriteArray("ExtraFields");
        settings.setArrayIndex(0);
        settings.setValue("name", "记录量1");
        settings.setValue("unit", "单位1");
        settings.endArray();

        qDebug() << "Created default table header in" << iniPath;

        // 重新读取
        size = settings.beginReadArray("ExtraFields");
    }

    // 固定表格为7行
    ui->extraInfoTable->setRowCount(7);

    // 加载保存的表头（最多7个）
    int loadCount = qMin(size, 7);
    for (int i = 0; i < loadCount; ++i) {
        settings.setArrayIndex(i);
        QString name = settings.value("name").toString();
        QString unit = settings.value("unit").toString();

        QTableWidgetItem *nameItem = new QTableWidgetItem(name);
        QTableWidgetItem *unitItem = new QTableWidgetItem(unit);
        QTableWidgetItem *dataItem = new QTableWidgetItem("");

        ui->extraInfoTable->setItem(i, 0, nameItem);
        ui->extraInfoTable->setItem(i, 1, unitItem);
        ui->extraInfoTable->setItem(i, 2, dataItem);
    }

    // 填充剩余空行
    for (int i = loadCount; i < 7; ++i) {
        QTableWidgetItem *nameItem = new QTableWidgetItem("");
        QTableWidgetItem *unitItem = new QTableWidgetItem("");
        QTableWidgetItem *dataItem = new QTableWidgetItem("");

        ui->extraInfoTable->setItem(i, 0, nameItem);
        ui->extraInfoTable->setItem(i, 1, unitItem);
        ui->extraInfoTable->setItem(i, 2, dataItem);
    }

    settings.endArray();

    qDebug() << "Table header loaded from" << iniPath << "with" << loadCount << "entries, table set to 7 rows";
}

// ==================== 设备离线/恢复 + 状态灯联动 ====================

void MainWindow::setSystemStatusLed(int index, bool on, const QString &onColor)
{
    if (index < 0 || index >= 2 || !m_systemStatusLeds[index]) return;
    if (on) {
        m_systemStatusLeds[index]->setStyleSheet(QString(
            "QLabel { background-color: %1; border: none; border-radius: 4px; }"
        ).arg(onColor));
    } else {
        m_systemStatusLeds[index]->setStyleSheet(
            "QLabel { background-color: #555555; border: none; border-radius: 4px; }"
        );
    }
}

void MainWindow::onDeviceOffline(const QString &deviceName, quint8 slaveId)
{
    m_offlineDeviceNames.insert(deviceName);
    qDebug() << "Device offline:" << deviceName << "slaveId:" << slaveId;

    // 通信灯变红
    setSystemStatusLed(0, true, "#f44336");
    // 报警灯变红
    setSystemStatusLed(1, true, "#f44336");

    // 去抖：300ms内多个设备掉线合并为一条错误
    m_offlinePopupTimer->start(300);
}

void MainWindow::onDeviceOnline(const QString &deviceName, quint8 slaveId)
{
    m_offlineDeviceNames.remove(deviceName);
    qDebug() << "Device online:" << deviceName << "slaveId:" << slaveId;

    if (m_offlineDeviceNames.isEmpty()) {
        // 所有设备恢复：状态灯恢复绿色，清除错误提示
        setSystemStatusLed(0, true, "#00c853");
        setSystemStatusLed(1, false, "");
        clearInlineError("offline");
    }
}

void MainWindow::onAllDevicesOnlineChanged(bool allOnline)
{
    if (allOnline) {
        setSystemStatusLed(0, true, "#00c853");  // 通信正常
        setSystemStatusLed(1, false, "");        // 无报警
        clearInlineError("offline");
    }
}

void MainWindow::showOfflinePopup()
{
    if (m_offlineDeviceNames.isEmpty()) return;

    QStringList sorted = m_offlineDeviceNames.values();
    sorted.sort();
    showInlineError("offline", "设备离线：" + sorted.join("、"));
}

void MainWindow::showInlineError(const QString &key, const QString &msg)
{
    m_inlineErrors[key] = msg;
    refreshErrorLabel();
}

void MainWindow::clearInlineError(const QString &key)
{
    if (key.isEmpty())
        m_inlineErrors.clear();
    else
        m_inlineErrors.remove(key);
    refreshErrorLabel();
}

void MainWindow::refreshErrorLabel()
{
    if (!m_errorLabel) return;
    if (m_inlineErrors.isEmpty()) {
        m_errorLabel->clear();
        m_errorLabel->setStyleSheet(
            "color:transparent;background:#fafafa;border:1px solid #e0e0e0;"
            "border-radius:3px;padding:2px 6px;font-size:9pt;");
    } else {
        m_errorLabel->setText(QStringList(m_inlineErrors.values()).join("\n"));
        m_errorLabel->setStyleSheet(
            "color:#c62828;background:#ffebee;border:1px solid #ef9a9a;"
            "border-radius:3px;padding:2px 6px;font-size:9pt;");
    }
}

