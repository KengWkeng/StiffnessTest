#ifndef RAWDIAGNOSTIC_H
#define RAWDIAGNOSTIC_H

#include "experiment/HardwareInventory.h"
#include <QElapsedTimer>
#include <QFile>
#include <QPointer>
#include <QProcess>
#include <QTimer>
#include <functional>
#include <optional>

// 只读诊断内核：不依赖电机、Modbus 或 MotionClient，不授予周期反馈有效性。
namespace raw_diagnostic {
struct Channel {
    QString signalId, deviceId, rawType;
    int position = 0, alias = 0, channelIndex = 0, subIndex = 0;
    QJsonObject match;
};
struct Policy {
    int master = 0, pollMs = 0, timeoutMs = 0, maxTransactionMs = 0;
    QString executable;
    QVector<Channel> channels;
};
bool positiveInt(const QJsonValue &value);
bool configure(const HardwareInventory &inventory, Policy &out, QString &error);

// 只能构造固定的枚举、身份上传与模拟量上传，不接受任意命令名或参数。
struct Command {
    enum Kind { Slaves, Identity, Raw } kind = Slaves;
    int master = 0, position = 0, subIndex = 0;
    QString rawType;
};
QStringList arguments(const Command &command);
struct Reply { bool ok = false; QByteArray output; QString error; };

// 异步传输接口允许离线注入假设备，生产实现不经shell、不提权、不写设备。
class Transport : public QObject {
public:
    using Done = std::function<void(Reply)>;
    using QObject::QObject;
    virtual void request(const Command &, int timeoutMs, Done) = 0;
    virtual void cancel() = 0;
    virtual bool busy() const = 0;
    // 注入传输默认明确标为测试，模拟记录不能冒充现场采集证据。
    virtual QString sourceLabel() const { return QStringLiteral("TEST_SIMULATION"); }
};
// 默认传输绝不构造QProcess；工具授权与主程序硬件策略互不授予权限。
class DisabledTransport final : public Transport {
public:
    using Transport::Transport;
    QString sourceLabel() const override { return QStringLiteral("DISABLED"); }
    void request(const Command &, int, Done done) override;
    void cancel() override { ++m_generation; }
    bool busy() const override { return false; }
private:
    quint64 m_generation = 0;
};
// GUI配置显式选择的合成源；不创建进程、不连接总线，取消令牌使在途回调失效。
class FakeTransport final : public Transport {
public:
    explicit FakeTransport(const QJsonObject &snapshot);
    void request(const Command &, int, Done done) override;
    void cancel() override { ++m_generation;m_pending=false; }
    bool busy() const override { return m_pending; }
private:
    QJsonObject m_snapshot;
    quint64 m_generation=0,m_sequence=0;
    bool m_pending=false;
};
class CliTransport final : public Transport {
public:
    explicit CliTransport(const QString &executable, QObject *parent = nullptr);
    ~CliTransport() override;
    QString sourceLabel() const override { return QStringLiteral("hardware_sdo_disabled"); }
    bool busy() const override;
    void cancel() override;
    void request(const Command &command, int timeoutMs, Done done) override;
private:
    QPointer<QProcess> process;
    QString program;
};
bool parseNumber(const QByteArray &bytes, const QString &type, double &out);
bool topologyMatches(const QByteArray &bytes, const Channel &channel);
QString csv(QString value);

// 主机接收时刻不能代替设备采样时刻；源时间和源年龄始终未知。
struct Sample {
    QString session, utc, error;
    QString transportSource; // 每条UI通知携带来源，防止合成值被误当现场量。
    qint64 receivedNs = 0, elapsedNs = 0;
    quint64 sequence = 0;
    Channel channel;
    bool readSuccess = false, transactionAgeValid = false;
    std::optional<double> raw;
};
class Session final : public QObject {
public:
    explicit Session(Transport *transport, QObject *parent = nullptr);
    ~Session() override;
    bool running() const;
    bool start(const HardwareInventory &inventory, const QString &path, QString &error,
               std::function<void(bool)> configurationGuard = {});
    // 测试注入仅替换输出介质，身份和白名单校验仍与生产路径一致。
    bool startSink(const HardwareInventory &inventory, QIODevice *output, QString &error,
                   std::function<void(bool)> configurationGuard = {});
    void stop(const QString &reason = QStringLiteral("用户停止只读诊断"));
    std::function<void(const Sample &)> sampleReceived;
    std::function<void(const QString &)> statusChanged;
private:
    bool write(const QByteArray &bytes);
    void report(const QString &text);
    void complete(const QString &error = {});
    void beginChannel();
    void advance();
    Transport *transport;
    QTimer next;
    QElapsedTimer clock;
    QFile file;
    QIODevice *sink = nullptr;
    Policy policy;
    QString sessionId;
    bool active = false;
    quint64 generation = 0;
    QVector<quint64> sequences;
    int channelIndex = 0, step = 0;
    qint64 started = 0;
    Sample current;
    std::optional<double> pendingRaw;
    qint64 rawReceivedNs = 0;
    QString rawReceivedUtc;
    std::function<void(bool)> guard;
};
} // namespace raw_diagnostic
#endif // RAWDIAGNOSTIC_H
