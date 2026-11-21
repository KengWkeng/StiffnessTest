#ifndef DIAGNOSTICCONTROLLER_H
#define DIAGNOSTICCONTROLLER_H

#include "DiagnosticWorker.h"
#include <QPointer>
#include <QThread>
#include <atomic>
#include <memory>

class ConfigurationDocument;

// 仅作生命周期证据；QPointer只在join成功后读取，计数可跨线程观察。
struct DiagnosticLifetimeEvidence {
    QPointer<QObject> worker;
    std::atomic<int> destroyedCount{0};
};

// GUI线程只持有文档锁和状态；所有采集/CSV/事件日志I/O均由worker线程执行。
class DiagnosticController : public QObject
{
    Q_OBJECT
public:
    explicit DiagnosticController(const QString &eventLogPath, QObject *parent = nullptr);
    // 工厂在worker线程调用；离线测试注入fake，生产不暴露任意命令配置。
    DiagnosticController(DiagnosticTransportFactory factory, const QString &eventLogPath,
                         QObject *parent = nullptr);
    ~DiagnosticController() override;
    bool start(ConfigurationDocument *document, const QString &csvPath, QString &error);
    // 非窗口销毁/无主事件循环的收尾入口，有限等待；失败不强杀线程或跨线程析构worker。
    bool shutdownAndWait(unsigned long timeoutMs = 3000);
    std::shared_ptr<const DiagnosticLifetimeEvidence> lifetimeEvidence() const { return m_lifetime; }
    bool isRunning() const;
    bool isLogReady() const;
    bool isShutdown() const;
    QString eventLogPath() const;

public slots:
    void stop();
    void recordEvent(const QString &text);
    void shutdown();

signals:
    void runningChanged(bool running);
    void logReadyChanged(bool ready);
    void sampleAvailable(const raw_diagnostic::Sample &sample);
    void logRecord(const QString &record);
    void shutdownFinished();
    void startRequested(const QJsonObject &snapshot, const QString &csvPath, const QString &configurationPath);
    void stopRequested();
    void eventRequested(const QString &text);
    void notificationConsumed();
    void shutdownRequested();

private slots:
    void observeShutdownCompletion();
    void updateRunning(bool running);
    void receiveSample(const raw_diagnostic::Sample &sample);
    void receiveLog(const QString &record);

private:
    std::shared_ptr<DiagnosticLifetimeEvidence> m_lifetime;
    QPointer<QThread> m_thread;
    QPointer<ConfigurationDocument> m_document;
    QMetaObject::Connection m_documentDestroyed;
    QString m_eventLogPath;
    bool m_running = false;
    bool m_logReady = false;
    bool m_shuttingDown = false;
    bool m_shutdownFinished = false;
};
#endif // DIAGNOSTICCONTROLLER_H
