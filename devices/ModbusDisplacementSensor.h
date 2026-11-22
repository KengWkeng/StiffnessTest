#ifndef MODBUSDISPLACEMENTSENSOR_H
#define MODBUSDISPLACEMENTSENSOR_H

#include "IDisplacementSensor.h"
#include "experiment/ConfigManager.h"
#include "hal/ModbusTypes.h"
#include <QElapsedTimer>
#include <QPointer>
#include <limits>

class ModbusRtuAdapter;
class QTimer;

// 仅为非RT消费者提供失效标志；不是实时共享内存或经过标定的力控反馈。
struct DisplacementSample {
    bool valid = false;
    qint32 rawCounts = 0;
    double value_mm = std::numeric_limits<double>::quiet_NaN();
    quint64 sequence = 0;
    qint64 hostTimestampMs = 0; // 旧适配器收到回复时的主机墙钟，非物理采样时间。
    qint64 hostReceiveMonotonicMs = -1;
    QString status = "尚无数据";
};
Q_DECLARE_METATYPE(DisplacementSample)

// 保留唯一设备类与原管理接口；轮询、串口、CRC/异常帧仍由既有适配器/Qt处理。
class ModbusDisplacementSensor : public IDisplacementSensor {
    Q_OBJECT
public:
    static constexpr quint16 ReadAddress = 0x0037;
    static constexpr quint16 RegisterCount = 2;
    ModbusDisplacementSensor(const DisplacementSensorConfig &config,
                             ModbusRtuAdapter *adapter, QObject *parent = nullptr);
    void zero() override; // 本轮只读：拒绝写寄存器，不发zeroComplete。
    void requestDisplacement() override;
    DisplacementSample snapshot() const; // 只能在本QObject所属的非RT线程调用。
    static ModbusCommand readCommand(quint8 slaveId);
    static bool decodeRegisters(const QVector<quint16> &words, bool reverse,
                                qint32 &raw, double &millimetres);
signals:
    void sampleChanged(DisplacementSample sample); // 失效时NaN；序号仅在新有效样本时递增。
    void acquisitionError(QString error);
private slots:
    void onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);
private:
    void invalidate(const QString &reason);
    DisplacementSensorConfig m_config;
    QPointer<ModbusRtuAdapter> m_adapter;
    QElapsedTimer m_clock;
    QTimer *m_expiry;
    DisplacementSample m_sample;
    bool m_linkClosed = false; // 断开后必须重新创建设备，不接受迟到回复。
};
#endif
