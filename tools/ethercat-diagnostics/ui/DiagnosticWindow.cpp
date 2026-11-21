#include "DiagnosticWindow.h"
#include "ConfigurationPage.h"
#include "LogWindow.h"
#include "config/ConfigurationDocument.h"
#include "diagnostics/DiagnosticController.h"
#include <QAction>
#include <QCloseEvent>
#include <QDateTime>
#include <QTimeZone>
#include <QFileDialog>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenuBar>
#include <QMessageBox>
#include <QPushButton>
#include <QStatusBar>
#include <QTableWidget>
#include <QTabWidget>
#include <QVBoxLayout>

DiagnosticWindow::DiagnosticWindow(const QString &eventLogPath, QWidget *parent)
    : QMainWindow(parent)
{
    setWindowTitle(tr("EtherCAT配置与诊断附加工具（离线软件）"));
    resize(1000, 650);
    m_document = new ConfigurationDocument(this);
    m_controller = new DiagnosticController(eventLogPath, this);
    m_logWindow = new LogWindow(eventLogPath, this);
    auto *fileMenu = menuBar()->addMenu(tr("文件"));
    m_open = fileMenu->addAction(tr("加载配置…"));
    m_saveAs = fileMenu->addAction(tr("另存已校验配置…"));
    auto *showLog = menuBar()->addAction(tr("日志窗口"));
    auto *central = new QWidget(this);
    auto *layout = new QVBoxLayout(central);
    m_configurationPath = new QLabel(tr("未加载配置"), central);
    m_configurationPath->setWordWrap(true);
    layout->addWidget(m_configurationPath);
    auto *tabs = new QTabWidget(central);
    m_configurationPage = new ConfigurationPage(m_document, tabs);
    tabs->addTab(m_configurationPage, tr("配置管理"));
    auto *acquisition = new QWidget(tabs);
    auto *acquisitionLayout = new QVBoxLayout(acquisition);
    m_samples = new QTableWidget(0, 7, acquisition);
    m_samples->setHorizontalHeaderLabels({tr("信号"), tr("通道"), tr("类型"), tr("原始值"),
                                         tr("接收时刻（上海）"), tr("读取结果"), tr("源有效性")});
    m_samples->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_samples->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    m_samples->horizontalHeader()->setStretchLastSection(true);
    acquisitionLayout->addWidget(m_samples);
    auto *buttons = new QHBoxLayout;
    m_start = new QPushButton(tr("开始只读采集并记录CSV…"), acquisition);
    m_stop = new QPushButton(tr("停止采集"), acquisition);
    buttons->addWidget(m_start);
    buttons->addWidget(m_stop);
    buttons->addStretch();
    acquisitionLayout->addLayout(buttons);
    tabs->addTab(acquisition, tr("原始量采集"));
    layout->addWidget(tabs);
    auto *notice = new QLabel(tr("离线版本：加载TEST_SIMULATION模拟配置可执行双路假采集；真实CLI仍关闭，不连接硬件。"
                                "原始量未标定、源年龄未知，不代表周期反馈或有效力值。"), central);
    notice->setWordWrap(true);
    layout->addWidget(notice);
    setCentralWidget(central);

    connect(m_open, &QAction::triggered, this, &DiagnosticWindow::openConfiguration);
    connect(m_saveAs, &QAction::triggered, this, &DiagnosticWindow::saveConfigurationAs);
    connect(showLog, &QAction::triggered, m_logWindow, &QWidget::show);
    connect(m_start, &QPushButton::clicked, this, &DiagnosticWindow::startAcquisition);
    connect(m_stop, &QPushButton::clicked, m_controller, &DiagnosticController::stop);
    connect(m_document, &ConfigurationDocument::documentChanged, this, &DiagnosticWindow::updateActions);
    connect(m_configurationPage, &ConfigurationPage::pendingEditsChanged, this, &DiagnosticWindow::updateActions);
    connect(m_configurationPage, &ConfigurationPage::message, m_controller, &DiagnosticController::recordEvent);
    connect(m_controller, &DiagnosticController::sampleAvailable, this, &DiagnosticWindow::showSample);
    connect(m_controller, &DiagnosticController::logRecord, m_logWindow, &LogWindow::appendRecord);
    connect(m_controller, &DiagnosticController::logRecord, this, [this](const QString &text) {
        statusBar()->showMessage(text);
    });
    connect(m_controller, &DiagnosticController::runningChanged, this, [this](bool running) {
        if (!running) {
            for (int row = 0; row < m_samples->rowCount(); ++row) {
                m_samples->item(row, 3)->setText(tr("已停止，当前值无效"));
                m_samples->item(row, 6)->setText(tr("未知 / 非周期反馈"));
            }
        }
        updateActions();
    });
    connect(m_controller, &DiagnosticController::logReadyChanged, this, &DiagnosticWindow::updateActions);
    connect(m_controller, &DiagnosticController::shutdownFinished, this, &QWidget::close);
    m_controller->recordEvent(tr("附加工具已打开，未执行设备读取；事件日志采用Asia/Shanghai时间。"));
    updateActions();
}

DiagnosticWindow::~DiagnosticWindow()
{
    m_controller->stop();
}

bool DiagnosticWindow::confirmDiscardEdits()
{
    if (!m_document->isModified() && !m_configurationPage->hasPendingEdits())
        return true;
    return QMessageBox::question(this, tr("配置尚未另存"), tr("放弃当前未保存的配置修改？"),
                                  QMessageBox::Yes | QMessageBox::No, QMessageBox::No) == QMessageBox::Yes;
}

void DiagnosticWindow::openConfiguration()
{
    if (!confirmDiscardEdits())
        return;
    const auto path = QFileDialog::getOpenFileName(this, tr("加载现场配置"), {}, tr("JSON配置 (*.json)"));
    if (path.isEmpty())
        return;
    QString error;
    if (!m_document->load(path, error)) {
        QMessageBox::warning(this, tr("配置未加载"), error);
        return;
    }
    m_samples->setRowCount(0);
    m_configurationPage->reload();
    m_controller->recordEvent(tr("已加载配置：%1；未自动启动采集。").arg(path));
}

void DiagnosticWindow::saveConfigurationAs()
{
    const auto path = QFileDialog::getSaveFileName(this, tr("另存配置副本（不覆盖原件）"), {}, tr("JSON配置 (*.json)"));
    if (path.isEmpty())
        return;
    QString error;
    if (!m_document->saveAs(path, error)) {
        QMessageBox::warning(this, tr("配置未保存"), error);
        return;
    }
    m_controller->recordEvent(tr("已另存校验后的配置：%1；未自动连接设备。").arg(path));
}

void DiagnosticWindow::startAcquisition()
{
    const auto path = QFileDialog::getSaveFileName(this, tr("新建原始量CSV（不覆盖已有文件）"), {}, tr("CSV日志 (*.csv)"));
    if (path.isEmpty())
        return;
    QString error;
    m_samples->setRowCount(0);
    if (!m_controller->start(m_document, path, error))
        QMessageBox::warning(this, tr("采集未启动"), error);
    updateActions();
}

void DiagnosticWindow::updateActions()
{
    const bool fake=m_document->isLoaded() && m_document->inventory().document.value("rawDiagnostic").toObject().value("transport")==QJsonValue("test_simulation");
    setWindowTitle(fake ? tr("离线模拟 TEST_SIMULATION — 配置与双路假采集") : tr("EtherCAT配置与诊断附加工具（真实CLI禁止）"));
    const bool running = m_controller->isRunning();
    const bool pending = m_configurationPage->hasPendingEdits();
    m_open->setEnabled(!running);
    m_saveAs->setEnabled(m_document->isLoaded() && !running && !pending);
    m_start->setEnabled(m_document->isLoaded() && !m_document->isModified() &&
                        !pending && !running && m_controller->isLogReady());
    m_stop->setEnabled(running);
    m_configurationPath->setText(m_document->isLoaded()
        ? tr("配置：%1%2").arg(m_document->path(), m_document->isModified() ? tr("（内存副本已修改）") : QString())
        : tr("未加载配置"));
}

void DiagnosticWindow::showSample(const raw_diagnostic::Sample &sample)
{
    int row = 0;
    while (row < m_samples->rowCount() && m_samples->item(row, 0)->text() != sample.channel.signalId)
        ++row;
    if (row == m_samples->rowCount()) {
        m_samples->insertRow(row);
        for (int col = 0; col < m_samples->columnCount(); ++col)
            m_samples->setItem(row, col, new QTableWidgetItem);
    }
    const QStringList values = {
        sample.channel.signalId, QString::number(sample.channel.channelIndex), sample.channel.rawType,
        sample.raw ? QString::number(*sample.raw, 'g', 17) : tr("无效"), QDateTime::fromString(sample.utc, Qt::ISODateWithMs).toTimeZone(QTimeZone("Asia/Shanghai")).toString(Qt::ISODateWithMs),
        sample.readSuccess && sample.transactionAgeValid ? tr("读取成功（非采样有效）") : sample.error,
        sample.transportSource+tr(" / 未知 / 非周期反馈 / 非N")};
    for (int col = 0; col < values.size(); ++col)
        m_samples->item(row, col)->setText(values[col]);
}

void DiagnosticWindow::closeEvent(QCloseEvent *event)
{
    if (!m_closing && !confirmDiscardEdits()) {
        event->ignore();
        return;
    }
    m_closing = true;
    if (!m_controller->isShutdown()) {
        // 窗口继续处理事件，待后台取消读取、关闭CSV和日志、回收线程后再真正退出。
        m_controller->shutdown();
        setEnabled(false);
        event->ignore();
        return;
    }
    event->accept();
}
