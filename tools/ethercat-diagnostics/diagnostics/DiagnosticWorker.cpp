#include "DiagnosticWorker.h"
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QThread>
#include <QTimer>
#include <QTimeZone>
#include <utility>

DiagnosticWorker::DiagnosticWorker(DiagnosticTransportFactory factory, QString eventLogPath)
    : m_factory(std::move(factory)), m_eventLogPath(std::move(eventLogPath))
{
    // 构造时尚在GUI线程，故此处不创建任何定时器、会话或文件对象。
}

void DiagnosticWorker::initialize()
{
    Q_ASSERT(QThread::currentThread() == thread());
    m_eventLog = new QFile(m_eventLogPath, this);
    m_logReady = QDir().mkpath(QFileInfo(m_eventLogPath).absolutePath()) &&
        m_eventLog->open(QIODevice::WriteOnly | QIODevice::NewOnly);
    m_transport = m_factory();
    if (!m_transport || m_transport->thread() != thread() || m_transport->parent()) {
        // 工厂未转移所有权时不能跨线程删除或接管外部QObject。
        m_transport = nullptr;
        m_logReady = false;
        emit logReadyChanged(false);
        return;
    }
    m_transport->setParent(this);
    m_configurationSelectable=m_transport->sourceLabel()=="DISABLED";
    createSession();
    emit logReadyChanged(m_logReady);
    recordEvent(tr("后台线程已初始化；传输来源=%1；没有启动采集或自动访问设备。").arg(m_transport->sourceLabel()));
}

void DiagnosticWorker::createSession() {
    // Session中的值成员QTimer/QFile此时在worker线程构造，之后不再moveToThread。
    m_session = new raw_diagnostic::Session(m_transport, this);
    m_session->sampleReceived = [this](const raw_diagnostic::Sample &sample) {
        recordEvent(tr("%1/ch%2，seq=%3，类型%4，raw=%5，读取成功=%6，错误=%7；源年龄未知/非N/非周期")
            .arg(sample.channel.deviceId).arg(sample.channel.channelIndex).arg(sample.sequence)
            .arg(sample.channel.rawType).arg(sample.raw ? QString::number(*sample.raw, 'g', 17) : tr("无效"))
            .arg(sample.readSuccess).arg(sample.error));
        if (reserveNotification())
            emit sampleReady(sample);
    };
    m_session->statusChanged = [this](const QString &text) { recordEvent(text); };
}

bool DiagnosticWorker::reserveNotification()
{
    // UI未及时消费时最多积压128条通知；完整日志仍在本线程顺序写盘。
    if (m_pendingNotifications < 128) {
        ++m_pendingNotifications;
        return true;
    }
    if (!m_backpressureStopping && m_session && m_session->running()) {
        m_backpressureStopping = true;
        m_session->stop(tr("界面通知积压，已停止诊断；不得以丢弃文件记录维持采集。"));
        m_backpressureStopping = false;
    }
    return false;
}

void DiagnosticWorker::acknowledge()
{
    if (m_pendingNotifications > 0)
        --m_pendingNotifications;
}

void DiagnosticWorker::start(const QJsonObject &snapshot, const QString &csvPath,
                             const QString &configurationPath)
{
    if (m_shuttingDown || !m_logReady || !m_session) {
        recordEvent(tr("后台日志或采集线程尚未就绪，拒绝启动。"));
        emit runningChanged(false);
        return;
    }
    HardwareInventory inventory;
    QString error;
    if (!HardwareInventory::parse(snapshot, inventory, error)) {recordEvent(error);emit runningChanged(false);return;}
    if(m_configurationSelectable) {
        if(m_session->running() || m_transport->busy()) {recordEvent("仍有在途请求，拒绝更换传输");emit runningChanged(false);return;}
        delete m_session; m_session=nullptr;
        m_transport->cancel();delete m_transport;
        if(snapshot.value("rawDiagnostic").toObject().value("transport")==QJsonValue("test_simulation"))
            m_transport=new raw_diagnostic::FakeTransport(snapshot);
        else m_transport=new raw_diagnostic::DisabledTransport;
        m_transport->setParent(this);createSession();
        recordEvent("显式配置传输来源="+m_transport->sourceLabel()+"；不构造真实CLI");
    }
    if (!m_session->start(inventory, csvPath, error, [this](bool running) { emit runningChanged(running); })) {
        recordEvent(tr("启动被拒绝：%1").arg(error));
        emit runningChanged(false);
        return;
    }
    recordEvent(tr("配置快照：%1；原始量CSV：%2").arg(configurationPath, csvPath));
}

void DiagnosticWorker::stop()
{
    // 仅取消本工具只读进程并收尾文件，不发送设备停止/控制字。
    if (m_session)
        m_session->stop();
}

void DiagnosticWorker::recordEvent(const QString &text)
{
    const QString record = QDateTime::currentDateTimeUtc().toTimeZone(QTimeZone("Asia/Shanghai")).toString(Qt::ISODateWithMs)
        + QStringLiteral(" [Asia/Shanghai] ") + text;
    const auto bytes = (record + QLatin1Char('\n')).toUtf8();
    if (m_logReady && (m_eventLog->write(bytes) != bytes.size() || !m_eventLog->flush())) {
        // 先失效，避免停止回调再次触发递归写盘。
        m_logReady = false;
        emit logReadyChanged(false);
        stop();
        if (reserveNotification())
            emit logReady(tr("后台事件日志写盘失败，已停止只读采集。"));
    }
    if (reserveNotification())
        emit logReady(record);
}

void DiagnosticWorker::shutdown()
{
    if (m_shuttingDown)
        return;
    m_shuttingDown = true;
    stop();
    finishShutdown();
}

void DiagnosticWorker::finishShutdown()
{
    // kill后仍需异步处理QProcess::finished。禁止waitForFinished或在GUI线程析构活进程。
    if (m_transport && m_transport->busy()) {
        QTimer::singleShot(10, this, &DiagnosticWorker::finishShutdown);
        return;
    }
    delete m_session;
    m_session = nullptr;
    delete m_transport;
    m_transport = nullptr;
    if (m_eventLog) {
        if (m_logReady && !m_eventLog->flush()) {
            m_logReady = false;
            emit logReadyChanged(false);
        }
        m_eventLog->close();
    }
    emit finished();
}
