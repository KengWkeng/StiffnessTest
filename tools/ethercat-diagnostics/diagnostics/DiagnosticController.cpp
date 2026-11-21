#include "DiagnosticController.h"
#include "config/ConfigurationDocument.h"
#include <utility>
#include <QTimer>

DiagnosticController::DiagnosticController(const QString &eventLogPath, QObject *parent)
    : DiagnosticController([] { return new raw_diagnostic::DisabledTransport; },
                           eventLogPath, parent)
{
}

DiagnosticController::DiagnosticController(DiagnosticTransportFactory factory,
                                           const QString &eventLogPath, QObject *parent)
    : QObject(parent), m_eventLogPath(eventLogPath)
{
    qRegisterMetaType<raw_diagnostic::Sample>();
    // 线程自收尾，不作为GUI的QObject子对象；异常提前删除控制器也不会析构运行中QThread。
    auto *thread = new QThread;
    auto *worker = new DiagnosticWorker(std::move(factory), eventLogPath);
    m_lifetime = std::make_shared<DiagnosticLifetimeEvidence>();
    m_lifetime->worker = worker;
    connect(worker, &QObject::destroyed, [evidence = m_lifetime] { ++evidence->destroyedCount; });
    m_thread = thread;
    worker->moveToThread(thread);
    connect(thread, &QThread::started, worker, &DiagnosticWorker::initialize);
    connect(this, &DiagnosticController::startRequested, worker, &DiagnosticWorker::start);
    connect(this, &DiagnosticController::stopRequested, worker, &DiagnosticWorker::stop);
    connect(this, &DiagnosticController::eventRequested, worker, &DiagnosticWorker::recordEvent);
    connect(this, &DiagnosticController::notificationConsumed, worker, &DiagnosticWorker::acknowledge);
    connect(this, &DiagnosticController::shutdownRequested, worker, &DiagnosticWorker::shutdown);
    connect(worker, &DiagnosticWorker::runningChanged, this, &DiagnosticController::updateRunning);
    connect(worker, &DiagnosticWorker::sampleReady, this, &DiagnosticController::receiveSample);
    connect(worker, &DiagnosticWorker::logReady, this, &DiagnosticController::receiveLog);
    connect(worker, &DiagnosticWorker::logReadyChanged, this, [this](bool ready) {
        m_logReady = ready;
        emit logReadyChanged(ready);
    });
    connect(worker, &DiagnosticWorker::finished, thread, &QThread::quit, Qt::DirectConnection);
    connect(thread, &QThread::finished, worker, &QObject::deleteLater);
    connect(thread, &QThread::finished, this, &DiagnosticController::observeShutdownCompletion);
    const QPointer<DiagnosticController> owner(this);
    connect(thread, &QThread::finished, thread, [thread, owner] {
        // 只有控制器异常提前销毁的分支自回收；正常GUI路径不做阻塞等待。
        if (!owner && thread->wait(1000)) thread->deleteLater();
    });
    thread->start();
}

void DiagnosticController::observeShutdownCompletion()
{
    if (m_shutdownFinished) return;
    if (m_thread && !m_thread->wait(0)) {
        QTimer::singleShot(10, this, &DiagnosticController::observeShutdownCompletion);
        return;
    }
    m_shutdownFinished = true;
    updateRunning(false);
    emit shutdownFinished();
}

DiagnosticController::~DiagnosticController()
{
    // 普通QObject删除和没有GUI事件循环时也必须收尾，不能依赖closeEvent。
    // 健康传输取消和写盘均在worker执行；只在此防御路径做有限join。
    shutdown();
    if (m_thread && m_thread->wait(3000)) {
        delete m_thread.data();
        m_thread = nullptr;
        m_shutdownFinished = true;
    } else if (m_thread) {
        qWarning("Diagnostic shutdown deadline exceeded; live worker retained, no forced termination");
    }
    // 超时不能安全强杀/销毁活线程。保留finished自收尾链；显式调用者可检查返回值。
    if (m_document) m_document->setLocked(false);
}

bool DiagnosticController::start(ConfigurationDocument *document, const QString &csvPath, QString &error)
{
    Q_ASSERT(QThread::currentThread() == thread());
    if (m_shuttingDown || m_running || !m_logReady || !document || !document->isLoaded() ||
        document->isModified() || document->isLocked()) {
        error = tr("请先加载已保存的配置并等待后台日志就绪；当前状态不能开始采集。");
        return false;
    }
    raw_diagnostic::Policy policy;
    const auto snapshot = document->inventory();
    if (!raw_diagnostic::configure(snapshot, policy, error))
        return false;
    m_document = document;
    disconnect(m_documentDestroyed);
    m_documentDestroyed = connect(document, &QObject::destroyed, this, &DiagnosticController::stop);
    // 排队启动前就锁定，避免GUI修改与worker取得快照之间存在竞态。
    m_document->setLocked(true);
    m_running = true;
    emit runningChanged(true);
    emit startRequested(snapshot.document, csvPath, document->path());
    error.clear();
    return true; // 仅表示已提交启动请求；文件失败由后台状态/日志异步报告。
}

void DiagnosticController::updateRunning(bool running)
{
    m_running = running;
    if (!running) {
        if (m_document)
            m_document->setLocked(false);
        m_document.clear();
        disconnect(m_documentDestroyed);
    }
    emit runningChanged(running);
}

void DiagnosticController::receiveSample(const raw_diagnostic::Sample &sample)
{
    emit notificationConsumed();
    if (m_running && !m_shuttingDown)
        emit sampleAvailable(sample);
}

void DiagnosticController::receiveLog(const QString &record)
{
    emit notificationConsumed();
    emit logRecord(record);
}

void DiagnosticController::stop()
{
    // 保持锁定直到worker确认停止；不会跨线程直接访问Session或QFile。
    emit stopRequested();
}

void DiagnosticController::recordEvent(const QString &text)
{
    if (!m_shuttingDown)
        emit eventRequested(text);
}

void DiagnosticController::shutdown()
{
    if (m_shuttingDown)
        return;
    m_shuttingDown = true;
    emit shutdownRequested();
}

bool DiagnosticController::shutdownAndWait(unsigned long timeoutMs)
{
    Q_ASSERT(QThread::currentThread() == thread());
    shutdown();
    if (m_thread && !m_thread->wait(timeoutMs)) return false;
    if (m_thread) {
        delete m_thread.data();
        m_thread = nullptr;
    }
    if (!m_shutdownFinished) {
        m_shutdownFinished = true;
        updateRunning(false);
        emit shutdownFinished();
    }
    return true;
}

bool DiagnosticController::isRunning() const { return m_running; }
bool DiagnosticController::isLogReady() const { return m_logReady && !m_shuttingDown; }
bool DiagnosticController::isShutdown() const { return m_shutdownFinished; }
QString DiagnosticController::eventLogPath() const { return m_eventLogPath; }
