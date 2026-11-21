#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "experiment/ConfigManager.h"
#include "experiment/DataRecorder.h"  // 包含 DataPoint 定义，用于 onDataPointRecorded 实现
#include "hal/ModbusRtuAdapter.h"
#include "devices/IMotor.h"
#include <QMessageBox>
#include <QCloseEvent>
#include <QFileDialog>
#include <QChartView>
#include <QValueAxis>
#include <QHeaderView>
#include <QFileInfo>
#include <limits>
#include <QLabel>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QPushButton>
#include <QFormLayout>
#include <QSignalBlocker>
#include <QSettings>
#include <QApplication>
#include <QCoreApplication>
#include <QPixmap>

// 注意：mainwindow.h 中只前向声明了 QLabel，这里需要完整定义才能 new QLabel 和调用成员函数
// （上面的 #include <QLabel> 已提供完整定义）

MainWindow::MainWindow(ConfigManager *config, ModbusRtuAdapter *adapter,
                       ExperimentRunner *runner, QWidget *parent)
    : QMainWindow(parent), ui(new Ui::MainWindow),
      m_config(config), m_adapter(adapter), m_runner(runner)
{
    ui->setupUi(this);
    setWindowTitle("刚度测试控制系统");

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

    m_chart2 = new QChart();
    m_chart2->addSeries(m_f2d2Series);
    m_chart2->createDefaultAxes();
    m_chart2->setTitle("F2-D2 力-位移");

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
    setupStiffnessControls();
    applyModeGuard();
    updateAutoTestLabels();
    setupMotorStatusLights();   // 电机每bit状态灯（参考界面1.png）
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
    // 手动模式下电机未归零时禁止直接关闭程序
    if (m_runner->state() == ExperimentState::ManualTest &&
        !m_runner->motorsAtZeroPosition(0.05)) {
        QMessageBox::warning(this, "操作受限",
            "结束手动实验前请先将电机位置归零，否则无法关闭程序。");
        event->ignore();
        return;
    }

    // 安全退出序列
    if (m_runner->state() == ExperimentState::AutoTest ||
        m_runner->state() == ExperimentState::ManualTest) {
        m_runner->emergencyStop();
    }
    m_adapter->stopPolling();
    m_adapter->disconnectDevice();
    event->accept();
}

// ==================== 信号槽连接 ====================

void MainWindow::setupUiConnections()
{
    // --- 状态机 ---
    connect(m_runner, &ExperimentRunner::stateChanged, this, &MainWindow::onStateChanged);
    connect(m_runner, &ExperimentRunner::stiffnessStatusUpdated, this, &MainWindow::onStiffnessStatusUpdated);
    connect(m_runner, &ExperimentRunner::zeroSetComplete, this, [this]() {
        updateInputLimits();
        applyModeGuard();
        ui->zeroStatusLabel->setText("零点: 已设置");
    });

    // --- 急停 / 回零 ---
    connect(ui->emergencyButton, &QPushButton::clicked, m_runner, &ExperimentRunner::emergencyStopOnly);
    connect(ui->goHomeButton, &QPushButton::clicked, m_runner, &ExperimentRunner::goHome);

    // --- 加载配置 / 连接设备 ---
    connect(ui->loadConfigButton, &QPushButton::clicked, this, &MainWindow::onLoadConfig);
    connect(ui->connectButton, &QPushButton::clicked, this, &MainWindow::onConnectDevice);

    // --- PREP 模式 ---
    connect(ui->moveM1Btn, &QPushButton::clicked, this, [this]() {
        m_runner->moveMotor(0, ui->m1TargetSpinBox->value(),
                             m_config->motorConfigs().at(0).defaultSpeed);
    });
    connect(ui->moveM2Btn, &QPushButton::clicked, this, [this]() {
        m_runner->moveMotor(1, ui->m2TargetSpinBox->value(),
                             m_config->motorConfigs().at(1).defaultSpeed);
    });
    connect(ui->prepEmergencyBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::emergencyStopOnly);
    connect(ui->setZeroButton, &QPushButton::clicked, m_runner, &ExperimentRunner::setMotorZero);
    connect(ui->loadCellZeroBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::setLoadCellZero);
    connect(ui->dispZeroBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::zeroDisplacementSensors);

    // --- MANUAL 模式 ---
    connect(ui->syncMoveBtn, &QPushButton::clicked, this, [this]() {
        m_runner->syncMoveToPosition(ui->syncTargetSpinBox->value(),
                                      m_config->motorConfigs().first().defaultSpeed);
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
        double speed = m_config->motorConfigs().first().defaultSpeed;
        m_runner->syncMoveToPosition(0.0, speed);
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
    connect(ui->stopAutoBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::stopAutoAndReturn);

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

        // 2. 手动实验模式下，电机未归零禁止切换
        if (m_runner->state() == ExperimentState::ManualTest &&
            !m_runner->motorsAtZeroPosition()) {
            allowSwitch = false;
            blockReason = "结束手动实验前请先将电机位置归零";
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

    // 状态变化时刷新保护机制
    updateManualZeroWarning();
    applyModeGuard();
}

void MainWindow::applyModeGuard()
{
    // 逻辑：
    // - 程序第一次运行且从未在硬件上设置过零点时，锁定 MANUAL/AUTO 标签（必须先在 PREP 完成设零）
    // - 一旦硬件设置过一次零点（m_hasEverSetZero == true），后续不再锁定标签切换，
    //   因为硬件零点不会因软件模式切换而失效。
    bool canAccessAdvancedTabs = m_runner->hasEverSetZero() || m_runner->isZeroSet();

    ui->tabWidget->setTabEnabled(1, canAccessAdvancedTabs);  // MANUAL tab
    ui->tabWidget->setTabEnabled(2, canAccessAdvancedTabs);  // AUTO tab
    refreshStiffnessControls();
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

void MainWindow::updateInputLimits()
{
    double maxMm = 60.0, minMm = -60.0;
    if (!m_runner->motors().isEmpty()) {
        if (m_runner->isZeroSet()) {
            maxMm = m_runner->motors().first()->softLimitForwardMm();
            minMm = m_runner->motors().first()->softLimitReverseMm();
        } else {
            maxMm = m_runner->motors().first()->debugInputLimitMm();
            minMm = -maxMm;
        }
    }
    ui->m1TargetSpinBox->setRange(minMm, maxMm);
    ui->m2TargetSpinBox->setRange(minMm, maxMm);
    ui->syncTargetSpinBox->setRange(minMm, maxMm);
}

// ==================== 监控更新 ====================

void MainWindow::onMotorStatusUpdated(int motorIndex, MotorStatus status)
{
    // 电机状态已简化，不再显示状态和速度标签
    // 只保留每bit独立灯更新

    // === 每bit独立灯更新（核心需求） ===
    if (motorIndex < 0 || motorIndex > 1) return;

    // 颜色定义（亮/灭）
    auto setLed = [](QLabel *led, bool on, const QString &onColor) {
        if (!led) return;
        if (on) {
            led->setStyleSheet(QString(
                "QLabel { background-color: %1; border: none; border-radius: 3px; }"
            ).arg(onColor));
        } else {
            led->setStyleSheet(
                "QLabel { background-color: #555555; border: none; border-radius: 3px; }"
            );
        }
    };

    // 顺序必须与 MotorStatus 位 + bitNames 一致
    setLed(m_motorStatusLeds[motorIndex][0], status.targetReached, "#00c853");   // 到位 - 绿
    setLed(m_motorStatusLeds[motorIndex][1], status.homingComplete, "#00c853");  // 回零完成 - 绿
    setLed(m_motorStatusLeds[motorIndex][2], status.running, "#2196f3");         // 运行中 - 蓝
    setLed(m_motorStatusLeds[motorIndex][3], status.fault, "#f44336");           // 故障 - 红（重要）
    setLed(m_motorStatusLeds[motorIndex][4], status.enabled, "#00c853");         // 使能 - 绿
    setLed(m_motorStatusLeds[motorIndex][5], status.posLimit, "#ff9800");        // 正软限位 - 橙
    setLed(m_motorStatusLeds[motorIndex][6], status.negLimit, "#ff9800");        // 负软限位 - 橙

    // 电机故障 bit3 → 系统报警灯联动
    m_motorFault[motorIndex] = status.fault;
    bool anyFault = m_motorFault[0] || m_motorFault[1];
    setSystemStatusLed(1, anyFault, "#f44336");
}

void MainWindow::onMotorPositionUpdated(int motorIndex, double pos_mm)
{
    QLabel *posLabel = (motorIndex == 0) ? ui->motor1PosLabel : ui->motor2PosLabel;
    posLabel->setText(QString("%1 mm").arg(pos_mm, 0, 'f', 4));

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
    ui->lcRaw1Label->setText(QString("原始: %1 N").arg(raw1, 0, 'f', 3));
    ui->lcRaw2Label->setText(QString("原始: %1 N").arg(raw2, 0, 'f', 3));
    ui->lcDisp1Label->setText(QString("%1 N").arg(disp1, 0, 'f', 3));
    ui->lcDisp2Label->setText(QString("%1 N").arg(disp2, 0, 'f', 3));
}

void MainWindow::onDisplacementUpdated(int sensorIndex, double value_mm)
{
    if (sensorIndex == 0)
        ui->disp1ValueLabel->setText(QString("%1 mm").arg(value_mm, 0, 'f', 3));
    else if (sensorIndex == 1)
        ui->disp2ValueLabel->setText(QString("%1 mm").arg(value_mm, 0, 'f', 3));
}

void MainWindow::onOverloadAlarm(int channel, double rawValue)
{
    showInlineError("overload", QString("⚠ 力传感器通道%1过载！%2 N")
        .arg(channel).arg(rawValue, 0, 'f', 3));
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

void MainWindow::updateAutoTestLabels()
{
    const auto &cfg = m_config->autoTestConfig();
    ui->autoEndPosValueLabel->setText(QString("%1 mm").arg(cfg.endPosition_mm, 0, 'f', 4));
    ui->autoStepValueLabel->setText(QString("%1 mm").arg(cfg.stepInterval_mm, 0, 'f', 4));
    ui->autoRoundsValueLabel->setText(QString::number(cfg.rounds));
    ui->autoDwellValueLabel->setText(QString("%1 ms").arg(cfg.dwellTimeMs));
    ui->lcAlarmLabel->setText(QString("报警限: %1 N").arg(m_config->loadCellConfig().rawAlarmLimit, 0, 'f', 1));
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

void MainWindow::setupMotorStatusLights()
{
    const QStringList bitNames = {
        "到位", "回零完成", "运行中", "故障", "使能", "正软限位", "负软限位"
    };

    // 动态创建容器（不在 .ui 中，避免 Designer 误删）
    QWidget *container = new QWidget();
    container->setObjectName("statusLightsContainer");
    container->setStyleSheet("QWidget#statusLightsContainer{background:#f8f8f8;border:1px solid #e0e0e0;border-radius:3px}");
    QVBoxLayout *containerLayout = new QVBoxLayout(container);
    containerLayout->setContentsMargins(8, 6, 8, 6);
    containerLayout->setSpacing(4);

    // 插入到 dataDisplayLayout 末尾
    QVBoxLayout *dataLayout = qobject_cast<QVBoxLayout*>(ui->dataDisplayGroup->layout());
    if (dataLayout)
        dataLayout->addWidget(container);

    // 标题
    QLabel *sectionTitle = new QLabel("状态指示灯");
    sectionTitle->setStyleSheet("font-weight:bold; font-size:11pt; padding:4px 0;");
    containerLayout->addWidget(sectionTitle);

    // 用 em 单位（字体高度）作为灯尺寸基准，不受 DPI 影响
    const int ledSizeEm = fontMetrics().height();
    const int ledSize = qMax(ledSizeEm, 18);  // 至少 18 逻辑像素

    // 每电机一行
    for (int m = 0; m < 2; ++m) {
        QHBoxLayout *row = new QHBoxLayout();
        row->setSpacing(6);

        QLabel *title = new QLabel(QString("电机%1:").arg(m + 1));
        title->setStyleSheet("font-weight:bold;");
        title->setMinimumWidth(fontMetrics().horizontalAdvance("电机1:") + 4);
        title->setMaximumWidth(fontMetrics().horizontalAdvance("电机1:") + 16);
        row->addWidget(title);

        for (int b = 0; b < 7; ++b) {
            QLabel *led = new QLabel();
            led->setFixedSize(ledSize, ledSize);
            led->setStyleSheet(
                "QLabel { background-color: #555555; border: none; border-radius: 3px; }"
            );
            m_motorStatusLeds[m][b] = led;

            QLabel *nameLabel = new QLabel(bitNames[b]);
            nameLabel->setStyleSheet("border: none; background: transparent;");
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
    QString filePath = QFileDialog::getOpenFileName(
        this, "选择配置文件", ".", "JSON 文件 (*.json);;所有文件 (*)");
    if (filePath.isEmpty()) return;

    if (!m_config->loadFromFile(filePath)) {
        showInlineError("config", "配置加载失败：" + m_config->lastError());
        return;
    }
    ui->serialStatusLabel->setText(
        m_config->serialPortConfig().portName);
    ui->serialStatusLabel->setStyleSheet("color: #28a745;");
    // ui->messageLabel->setText("配置已加载: " + filePath);  // 状态栏已隐藏
    qDebug() << "Config loaded:" << filePath;
    updateAutoTestLabels();
}

void MainWindow::onConnectDevice()
{
    if (m_connected) {
        QMessageBox::information(this, "提示", "设备已连接");
        return;
    }

    m_adapter->connectToDevice(m_config->serialPortConfig(),
                               m_config->modbusConfig());
    m_runner->initialize(m_adapter);

    m_connected = true;
    ui->connectionStatusLabel->setText("已连接");
    ui->connectionStatusLabel->setStyleSheet(
        "color: #28a745; padding: 2px 6px;"
        "border: 1px solid #28a745; border-radius: 3px;");
    updateInputLimits();
    applyModeGuard();
    // ui->messageLabel->setText("设备已连接，进入准备模式");  // 状态栏已隐藏
    qDebug() << "Device connected, entering ready mode";
}

// ==================== 表头保存/加载 ====================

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



// ==================== 两阶段对称加载（MotionClient / StiffnessFacade） ====================

void MainWindow::setupStiffnessControls()
{
    if (!ui->autoControlGroup)
        return;
    auto *parentWidget = ui->autoControlGroup->parentWidget();
    auto *parentLayout = parentWidget ? qobject_cast<QVBoxLayout*>(parentWidget->layout()) : nullptr;
    if (!parentLayout)
        return;

    m_stiffnessGroup = new QGroupBox(QStringLiteral("两阶段对称加载（经运动接口）"), parentWidget);
    m_stiffnessGroup->setStyleSheet(ui->autoControlGroup->styleSheet());
    auto *outer = new QVBoxLayout(m_stiffnessGroup);

    auto *note = new QLabel(QStringLiteral(
        "下列阈值须由操作者显式勾选填写，软件不代填未验证值。"
        "阶段 B 不会自动开始。s=(qL+qR)/2 为平均单侧进给，夹口总闭合量为 2s；阶段 B 保留平衡偏置。"
        "软件停止不是硬件 STO / 急停，也不会自动回零。"));
    note->setWordWrap(true);
    note->setStyleSheet("color:#555;font-weight:normal;");
    outer->addWidget(note);

    auto *form = new QFormLayout();
    auto addCriterion = [&](const QString &title, QCheckBox **chk, QWidget *editor) {
        *chk = new QCheckBox(QStringLiteral("已填写"));
        (*chk)->setChecked(false);
        auto *row = new QWidget();
        auto *h = new QHBoxLayout(row);
        h->setContentsMargins(0, 0, 0, 0);
        h->addWidget(*chk);
        h->addWidget(editor, 1);
        form->addRow(title, row);
    };

    m_critContactSpin = new QDoubleSpinBox();
    m_critContactSpin->setRange(0.0, 1.0e6);
    m_critContactSpin->setDecimals(3);
    m_critContactSpin->setSuffix(QStringLiteral(" N"));
    addCriterion(QStringLiteral("接触力阈值"), &m_critContactChk, m_critContactSpin);

    m_critForceDiffSpin = new QDoubleSpinBox();
    m_critForceDiffSpin->setRange(0.0, 1.0e6);
    m_critForceDiffSpin->setDecimals(3);
    m_critForceDiffSpin->setSuffix(QStringLiteral(" N"));
    addCriterion(QStringLiteral("力差上限"), &m_critForceDiffChk, m_critForceDiffSpin);

    m_critVelSettleSpin = new QDoubleSpinBox();
    m_critVelSettleSpin->setRange(0.0, 1.0e6);
    m_critVelSettleSpin->setDecimals(4);
    m_critVelSettleSpin->setSuffix(QStringLiteral(" mm/s"));
    addCriterion(QStringLiteral("速度沉降上限"), &m_critVelSettleChk, m_critVelSettleSpin);

    m_critWindowSpin = new QSpinBox();
    m_critWindowSpin->setRange(1, 1000000);
    m_critWindowSpin->setSuffix(QStringLiteral(" ms"));
    addCriterion(QStringLiteral("稳定窗口"), &m_critWindowChk, m_critWindowSpin);

    m_critTimeoutSpin = new QSpinBox();
    m_critTimeoutSpin->setRange(1, 1000000);
    m_critTimeoutSpin->setSuffix(QStringLiteral(" ms"));
    addCriterion(QStringLiteral("传感器超时"), &m_critTimeoutChk, m_critTimeoutSpin);

    m_loadingIncSpin = new QDoubleSpinBox();
    m_loadingIncSpin->setRange(-1.0e6, 1.0e6);
    m_loadingIncSpin->setDecimals(4);
    m_loadingIncSpin->setSuffix(QStringLiteral(" mm"));
    addCriterion(QStringLiteral("阶段 B 同步位移增量"), &m_loadingIncChk, m_loadingIncSpin);

    outer->addLayout(form);

    m_stiffnessPhaseLabel = new QLabel(QStringLiteral("阶段: 空闲"));
    m_stiffnessCoordLabel = new QLabel(QStringLiteral("s, b: 应用轴坐标尚未接入（不把位移传感器自动当作电机 q）"));
    m_stiffnessQualityLabel = new QLabel(QStringLiteral("平衡质量: —"));
    m_stiffnessCoordLabel->setWordWrap(true);
    m_stiffnessQualityLabel->setWordWrap(true);
    outer->addWidget(m_stiffnessPhaseLabel);
    outer->addWidget(m_stiffnessCoordLabel);
    outer->addWidget(m_stiffnessQualityLabel);

    auto *btns = new QHBoxLayout();
    m_startBalanceBtn = new QPushButton(QStringLiteral("开始力平衡（阶段 A）"));
    m_startPhaseBBtn = new QPushButton(QStringLiteral("开始同步位移加载（阶段 B）"));
    m_softwareStopBtn = new QPushButton(QStringLiteral("软件停止"));
    m_startPhaseBBtn->setEnabled(false);
    m_softwareStopBtn->setToolTip(QStringLiteral("软件停止不是硬件 STO / 急停，也不会自动回零。"));
    btns->addWidget(m_startBalanceBtn);
    btns->addWidget(m_startPhaseBBtn);
    btns->addWidget(m_softwareStopBtn);
    btns->addStretch();
    outer->addLayout(btns);

    const int idx = parentLayout->indexOf(ui->autoControlGroup);
    parentLayout->insertWidget(idx, m_stiffnessGroup);

    connect(m_startBalanceBtn, &QPushButton::clicked, this, &MainWindow::onStartForceBalance);
    connect(m_startPhaseBBtn, &QPushButton::clicked, this, &MainWindow::onStartSynchronousLoading);
    connect(m_softwareStopBtn, &QPushButton::clicked, this, &MainWindow::onSoftwareStop);
    refreshStiffnessControls();
}

void MainWindow::refreshStiffnessControls()
{
    if (!m_startPhaseBBtn)
        return;
    const auto st = m_runner->stiffnessFacadeStatus();
    const bool qualified = st.phase == motion::StiffnessPhase::BalanceQualified;
    m_startPhaseBBtn->setEnabled(qualified);
    onStiffnessStatusUpdated();
}

void MainWindow::onStiffnessStatusUpdated()
{
    if (!m_stiffnessPhaseLabel)
        return;
    const auto st = m_runner->stiffnessFacadeStatus();
    const char *phase = "空闲";
    switch (st.phase) {
    case motion::StiffnessPhase::Idle: phase = "空闲"; break;
    case motion::StiffnessPhase::ContactSeek: phase = "寻找接触"; break;
    case motion::StiffnessPhase::Balancing: phase = "力平衡中"; break;
    case motion::StiffnessPhase::BalanceQualified: phase = "平衡已合格"; break;
    case motion::StiffnessPhase::SynchronousLoading: phase = "同步位移加载"; break;
    case motion::StiffnessPhase::Stopping: phase = "软件停止中"; break;
    case motion::StiffnessPhase::Faulted: phase = "故障锁存"; break;
    }
    m_stiffnessPhaseLabel->setText(QStringLiteral("阶段: %1").arg(QString::fromUtf8(phase)));

    const auto coord = m_runner->stiffnessCoordinates();
    if (coord.valid && coord.fromApplicationAxes) {
        m_stiffnessCoordLabel->setText(
            QStringLiteral("s=%1 mm（平均单侧进给，总闭合 2s=%2 mm），b=%3 mm（差动偏置）")
                .arg(coord.s.mm(), 0, 'f', 4)
                .arg(2.0 * coord.s.mm(), 0, 'f', 4)
                .arg(coord.b.mm(), 0, 'f', 4));
    } else {
        m_stiffnessCoordLabel->setText(
            QStringLiteral("s, b: 应用轴坐标尚未接入（不把位移传感器自动当作电机 q）"));
    }

    const auto q = st.quality;
    m_stiffnessQualityLabel->setText(
        QStringLiteral("平衡质量: 力有效 L/R=%1/%2，可配对=%3，接触=%4，力差=%5，速度沉降=%6，窗口=%7，保护清除=%8，合格=%9")
            .arg(q.leftForceValid ? "是" : "否")
            .arg(q.rightForceValid ? "是" : "否")
            .arg(q.pairable ? "是" : "否")
            .arg(q.contactEstablished ? "是" : "否")
            .arg(q.forceDifferenceOk ? "是" : "否")
            .arg(q.velocitySettled ? "是" : "否")
            .arg(q.windowSatisfied ? "是" : "否")
            .arg(q.protectiveClear ? "是" : "否")
            .arg(q.qualified ? "是" : "否"));
    m_startPhaseBBtn->setEnabled(st.phase == motion::StiffnessPhase::BalanceQualified);
}

void MainWindow::onStartForceBalance()
{
    motion::StiffnessFacadeRequest req{};
    req.left = motion::AxisId{1};
    req.right = motion::AxisId{2};

    auto require = [](QCheckBox *chk) { return chk && chk->isChecked(); };
    if (require(m_critContactChk)) {
        req.criteria.contactThresholdProvided = true;
        req.criteria.contactThreshold = motion::Newtons::from_n(m_critContactSpin->value());
    }
    if (require(m_critForceDiffChk)) {
        req.criteria.forceDifferenceProvided = true;
        req.criteria.forceDifferenceMax = motion::Newtons::from_n(m_critForceDiffSpin->value());
    }
    if (require(m_critVelSettleChk)) {
        req.criteria.velocitySettleProvided = true;
        req.criteria.velocitySettleMax = motion::MetresPerSecond::from_mm_s(m_critVelSettleSpin->value());
    }
    if (require(m_critWindowChk)) {
        req.criteria.windowProvided = true;
        req.criteria.stableWindow = motion::DurationNs::from_ms(m_critWindowSpin->value());
    }
    if (require(m_critTimeoutChk)) {
        req.criteria.sensorTimeoutProvided = true;
        req.criteria.sensorTimeout = motion::DurationNs::from_ms(m_critTimeoutSpin->value());
    }
    if (require(m_loadingIncChk)) {
        req.loadingIncrementProvided = true;
        req.loadingIncrement = motion::Metres::from_mm(m_loadingIncSpin->value());
    }

    if (!motion::balanceCriteriaComplete(req.criteria)) {
        QMessageBox::warning(this, QStringLiteral("判据不完整"),
            QStringLiteral("请勾选并填写全部平衡判据。软件不代填未验证阈值。"));
        return;
    }
    if (!m_runner->startForceBalance(req)) {
        QMessageBox::warning(this, QStringLiteral("无法开始力平衡"),
            QStringLiteral("请确认已在自动测试模式且零点已设置，并检查判据是否完整。"));
    }
}

void MainWindow::onStartSynchronousLoading()
{
    if (!m_runner->startSynchronousLoading()) {
        QMessageBox::warning(this, QStringLiteral("无法进入阶段 B"),
            QStringLiteral("须先达到“平衡已合格”，并且已填写同步位移增量。阶段 B 不会自动开始。"));
    }
}

void MainWindow::onSoftwareStop()
{
    if (!m_runner->requestSoftwareStop()) {
        QMessageBox::information(this, QStringLiteral("软件停止"),
            QStringLiteral("当前没有可停止的刚度加载会话。软件停止不是硬件 STO，也不会自动回零。"));
    }
}
