#ifndef DIAGNOSTICWORKER_H
#define DIAGNOSTICWORKER_H

#include "RawDiagnostic.h"
#include <QFile>
#include <QObject>
#include <functional>

Q_DECLARE_METATYPE(raw_diagnostic::Sample)
using DiagnosticTransportFactory = std::function<raw_diagnostic::Transport *()>;

// 仅在专用线程内创建传输、定时器、会话和日志文件；不持有GUI文档或控件。
class DiagnosticWorker : public QObject
{
    Q_OBJECT
public:
    explicit DiagnosticWorker(DiagnosticTransportFactory factory, QString eventLogPath);

public slots:
    void initialize();
    void start(const QJsonObject &snapshot, const QString &csvPath, const QString &configurationPath);
    void stop();
    void recordEvent(const QString &text);
    void acknowledge();
    void shutdown();

signals:
    void logReadyChanged(bool ready);
    void runningChanged(bool running);
    void sampleReady(const raw_diagnostic::Sample &sample);
    void logReady(const QString &record);
    void finished();

private:
    void createSession();
    bool m_configurationSelectable = false;
    bool reserveNotification();
    void finishShutdown();
    DiagnosticTransportFactory m_factory;
    QString m_eventLogPath;
    raw_diagnostic::Transport *m_transport = nullptr;
    raw_diagnostic::Session *m_session = nullptr;
    QFile *m_eventLog = nullptr;
    bool m_logReady = false;
    bool m_shuttingDown = false;
    bool m_backpressureStopping = false;
    int m_pendingNotifications = 0;
};
#endif // DIAGNOSTICWORKER_H
