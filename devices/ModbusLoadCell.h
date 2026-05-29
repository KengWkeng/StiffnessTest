#ifndef MODBUSLOADCELL_H
#define MODBUSLOADCELL_H

#include "ILoadCell.h"
#include "experiment/ConfigManager.h"

class ModbusRtuAdapter;

// Modbus 力传感器实现 — 软件置零 + 原始值过载检测
class ModbusLoadCell : public ILoadCell {
    Q_OBJECT
public:
    ModbusLoadCell(const LoadCellConfig &config, ModbusRtuAdapter *adapter, QObject *parent = nullptr);

    void setZero() override;
    void requestForce() override;
    double rawAlarmLimit() const override { return m_config.rawAlarmLimit; }

private slots:
    void onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);

private:
    LoadCellConfig m_config;
    ModbusRtuAdapter *m_adapter;
    double m_zeroCh1 = 0.0;   // 通道1偏移量(N)
    double m_zeroCh2 = 0.0;   // 通道2偏移量(N)
    bool m_pendingZero = false;  // 等待置零读数
};

#endif // MODBUSLOADCELL_H
