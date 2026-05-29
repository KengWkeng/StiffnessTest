#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "experiment/ConfigManager.h"
#include "experiment/DataRecorder.h"
#include "hal/ModbusRtuAdapter.h"
#include "devices/IMotor.h"
#include <QMessageBox>
#include <QCloseEvent>
#include <QFileDialog>
#include <QChartView>
#include <QValueAxis>
#include <QHeaderView>

MainWindow::MainWindow(ConfigManager *config, ModbusRtuAdapter *adapter,
                       ExperimentRunner *runner, QWidget *parent)
    : QMainWindow(parent), ui(new Ui::MainWindow),
      m_config(config), m_adapter(adapter), m_runner(runner)
{
    ui->setupUi(this);
    setWindowTitle("刚度测试控制系统");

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

    // 隐藏 extraInfoTable 垂直表头（.ui 属性在 Qt 6.10 中不支持）
    ui->extraInfoTable->verticalHeader()->setVisible(false);

    setupUiConnections();
    applyModeGuard();
    updateAutoTestLabels();
}

MainWindow::~MainWindow() { delete ui; }

void MainWindow::closeEvent(QCloseEvent *event)
{
    // 安全退出序列（spec Section 14）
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
    connect(m_runner, &ExperimentRunner::zeroSetComplete, this, [this]() {
        updateInputLimits();
        applyModeGuard();
        ui->zeroStatusLabel->setText("零点: 已设置");
    });

    // --- 急停按钮 ---
    connect(ui->emergencyButton, &QPushButton::clicked, m_runner, &ExperimentRunner::emergencyStop);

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
    connect(ui->stopM1Btn, &QPushButton::clicked, this, [this]() {
        m_runner->stopMotor(0);
    });
    connect(ui->stopM2Btn, &QPushButton::clicked, this, [this]() {
        m_runner->stopMotor(1);
    });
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
            QString value = ui->extraInfoTable->item(row, 2) ?
                ui->extraInfoTable->item(row, 2)->text() : "";
            if (!name.isEmpty())
                extras.append({name, value});
        }
        m_runner->manualCapture(extras);
    });
    connect(ui->returnToZeroBtn, &QPushButton::clicked, this, [this]() {
        double speed = m_config->motorConfigs().first().defaultSpeed;
        m_runner->syncMoveToPosition(0.0, speed);
    });

    // --- MANUAL 模式: 停止所有电机 ---
    connect(ui->manualStopAllBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::stopAllMotors);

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

    // --- Tab 切换：切换模式 ---
    connect(ui->tabWidget, &QTabWidget::currentChanged, this, [this](int idx) {
        switch (idx) {
        case 0:  // PREP tab — 仅从 Ready 返回时弹窗确认
            if (m_runner->state() == ExperimentState::Ready) {
                auto r = QMessageBox::question(this, "确认返回准备模式",
                    "确定返回准备模式？零点将失效，请确保已处于安全位置。",
                    QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
                if (r == QMessageBox::Yes) {
                    m_runner->returnToPrep();
                    ui->zeroStatusLabel->setText("零点: 未设置");
                    updateInputLimits();
                    applyModeGuard();
                } else {
                    ui->tabWidget->setCurrentIndex(1);
                }
            }
            break;
        case 1:  // MANUAL tab
            m_runner->enterManualTest();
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
        ui->messageLabel->setText(msg);
    });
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
    ui->modeLabel->setText("模式: " + modeText);
}

void MainWindow::applyModeGuard()
{
    bool zeroSet = m_runner->isZeroSet();
    ui->tabWidget->setTabEnabled(1, zeroSet);  // MANUAL tab
    ui->tabWidget->setTabEnabled(2, zeroSet);  // AUTO tab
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
    QString statusText;
    if (status.fault) statusText = "故障";
    else if (status.running) statusText = "运行中";
    else if (status.targetReached) statusText = "到位";
    else statusText = "停止";

    QLabel *statusLabel = (motorIndex == 0) ? ui->motor1StatusLabel : ui->motor2StatusLabel;
    statusLabel->setText(statusText);
}

void MainWindow::onMotorPositionUpdated(int motorIndex, double pos_mm)
{
    QLabel *posLabel = (motorIndex == 0) ? ui->motor1PosLabel : ui->motor2PosLabel;
    posLabel->setText(QString("位置: %1 mm").arg(pos_mm, 0, 'f', 4));
}

void MainWindow::onLoadCellUpdated(double raw1, double raw2, double disp1, double disp2)
{
    ui->lcRaw1Label->setText(QString("原始: %1 N").arg(raw1, 0, 'f', 3));
    ui->lcRaw2Label->setText(QString("原始: %1 N").arg(raw2, 0, 'f', 3));
    ui->lcDisp1Label->setText(QString("力1: %1 N").arg(disp1, 0, 'f', 3));
    ui->lcDisp2Label->setText(QString("力2: %1 N").arg(disp2, 0, 'f', 3));
}

void MainWindow::onDisplacementUpdated(int sensorIndex, qint32 value)
{
    if (sensorIndex == 0)
        ui->disp1ValueLabel->setText(QString("位移1: %1").arg(value));
    else if (sensorIndex == 1)
        ui->disp2ValueLabel->setText(QString("位移2: %1").arg(value));
}

void MainWindow::onOverloadAlarm(int channel, double rawValue)
{
    QMessageBox::critical(this, "过载报警",
        QString("力传感器通道%1过载！值: %2 N，已触发急停+回零")
            .arg(channel).arg(rawValue, 0, 'f', 3));
}

void MainWindow::onAutoProgressUpdated(int round, int total, int step, int totalSteps)
{
    ui->autoProgressLabel->setText(
        QString("进度: Round %1/%2 | Step %3/%4")
            .arg(round).arg(total).arg(step).arg(totalSteps));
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
}

// ==================== 手动加载配置 / 连接设备 ====================

void MainWindow::onLoadConfig()
{
    QString filePath = QFileDialog::getOpenFileName(
        this, "选择配置文件", ".", "JSON 文件 (*.json);;所有文件 (*)");
    if (filePath.isEmpty()) return;

    if (!m_config->loadFromFile(filePath)) {
        QMessageBox::warning(this, "配置加载失败", m_config->lastError());
        return;
    }
    ui->serialStatusLabel->setText(
        m_config->serialPortConfig().portName);
    ui->serialStatusLabel->setStyleSheet("color: #28a745;");
    ui->messageLabel->setText("配置已加载: " + filePath);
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
    ui->messageLabel->setText("设备已连接，进入准备模式");
}
