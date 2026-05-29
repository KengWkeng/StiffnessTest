#ifndef MODBUSDISPLACEMENTSENSOR_H
#define MODBUSDISPLACEMENTSENSOR_H

#include "IDisplacementSensor.h"
#include "experiment/ConfigManager.h"

class ModbusRtuAdapter;

// Modbus 位移传感器实现 — 硬件清零 + 数据读取
class ModbusDisplacementSensor : public IDisplacementSensor {
    Q_OBJECT
public:
    ModbusDisplacementSensor(const DisplacementSensorConfig &config,
                             ModbusRtuAdapter *adapter, QObject *parent = nullptr);

    void zero() override;                 // Modbus 硬件清零
    void requestDisplacement() override;  // 异步查询

private slots:
    void onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);

private:
    DisplacementSensorConfig m_config;
    ModbusRtuAdapter *m_adapter;
    bool m_pendingZero = false;
};

#endif // MODBUSDISPLACEMENTSENSOR_H
