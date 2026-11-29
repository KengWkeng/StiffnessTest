#ifndef MODBUSRTUADAPTER_H
#define MODBUSRTUADAPTER_H

#include <QObject>
#include <QQueue>
#include <QTimer>
#include <QModbusRtuSerialClient>
#include <QModbusDataUnit>
#include <QHash>
#include "ModbusTypes.h"

struct SerialPortConfig;
struct ModbusConfig;

// Modbus 通信适配器，运行在 Thread 2 的事件循环中
// 三级优先级命令队列(P0急停/P1用户/P2轮询) + 固定周期轮询
class ModbusRtuAdapter : public QObject {
    Q_OBJECT
public:
    explicit ModbusRtuAdapter(QObject *parent = nullptr);
    ~ModbusRtuAdapter() override;

    // 连接/断开
    bool connectToDevice(const SerialPortConfig &serialCfg, const ModbusConfig &modbusCfg);
    void disconnectDevice();
    bool isConnected() const;

    // 命令入队（由设备实现类调用）
    void enqueueCommand(const ModbusCommand &cmd);
    // 急停两个电机（P0优先级，中止当前请求）
    void enqueueEmergencyStop(quint8 slaveId1, quint8 slaveId2);
    void abortAll();

    // 轮询控制
    void setPollingConfig(const QVector<PollTask> &tasks, int intervalMs);
    void setFrameGapMs(int gapMs) { m_frameGapMs = gapMs; }
    void setIoTimeout(int timeoutMs, int retries);
    void startPolling();
    void stopPolling();

signals:
    // 异步回复，携带时间戳（Thread 2 发出时打戳）
    void replyReceived(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);
    void replyError(quint8 slaveId, quint16 addr, QString error);
    void deviceTimeout(quint8 slaveId);   // 单设备连续超时（用于掉线告警）
    void deviceRecovered(quint8 slaveId); // 单设备恢复
    void busFault();       // 连续超时≥5次
    void disconnected();   // 串口断开

private slots:
    void onPollTimerTimeout();
    void processNextCommand();
    void onModbusReplyFinished();

private:
    void sendReadRequest(quint8 slaveId, quint16 startAddr, quint16 count);
    void sendWriteRequest(quint8 slaveId, quint16 startAddr, QVector<quint16> values);
    void recordSlaveTimeout(quint8 slaveId);
    void recordSlaveSuccess(quint8 slaveId);

    QModbusRtuSerialClient *m_client = nullptr;

    // 三级优先级命令队列
    QQueue<ModbusCommand> m_commandQueue;
    bool m_busy = false;       // 当前是否有请求在处理中

    // 轮询
    QTimer *m_pollTimer = nullptr;
    QVector<PollTask> m_pollTasks;
    int m_pollIndex = 0;
    bool m_pollingActive = false;
    int m_pollIntervalMs = 50;

    // 全量 burst 轮询状态
    bool m_inFullPollBurst = false;
    int m_pollBurstIndex = 0;
    quint8 m_currentRequestSlaveId = 0; // 当前在途请求的目标从机

    void sendNextPollInBurst();

    // 超时统计（全局 + 每从机）
    int m_consecutiveTimeouts = 0;
    QHash<quint8, int> m_slaveTimeouts;
    QHash<quint8, bool> m_slaveOffline; // 当前是否已标记掉线
    static constexpr int MAX_CONSECUTIVE_TIMEOUTS = 3;
    static constexpr int SLAVE_TIMEOUT_THRESHOLD = 1; // 单设备1次超时即告警

    int m_timeoutMs = 500;
    int m_numberOfRetries = 3;
    int m_frameGapMs = 0;
    bool m_timeoutPinned = false;
};

#endif // MODBUSRTUADAPTER_H
