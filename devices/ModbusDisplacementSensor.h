#ifndef MODBUSDISPLACEMENTSENSOR_H
#define MODBUSDISPLACEMENTSENSOR_H

#include "IDisplacementSensor.h"
#include "experiment/ConfigManager.h"

class ModbusRtuAdapter;

// Modbus 位移传感器实现：按说明书读 0x0037（2 寄存器）并写 0x0036 清零。
class ModbusDisplacementSensor : public IDisplacementSensor {
    Q_OBJECT
public:
    ModbusDisplacementSensor(const DisplacementSensorConfig &config,
                             ModbusRtuAdapter *adapter, QObject *parent = nullptr);

    void zero() override;                 // 功能码 0x06，写 0x0036 = 0x0001
    void requestDisplacement() override;  // 功能码 0x03，从 0x0037 读 2 个寄存器

private slots:
    void onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);
    void onAdapterError(quint8 slaveId, quint16 addr, const QString &error);
    void onAdapterDeviceTimeout(quint8 slaveId);

private:
    void reportFailure(const QString &reason, bool duringZero);

    DisplacementSensorConfig m_config;
    ModbusRtuAdapter *m_adapter;
    bool m_pendingZero = false;
    quint64 m_sampleSeq = 0;
};

#endif // MODBUSDISPLACEMENTSENSOR_H
