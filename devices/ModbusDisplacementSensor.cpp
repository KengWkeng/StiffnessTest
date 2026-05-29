#include "ModbusDisplacementSensor.h"
#include "hal/ModbusRtuAdapter.h"

ModbusDisplacementSensor::ModbusDisplacementSensor(const DisplacementSensorConfig &config,
                                                     ModbusRtuAdapter *adapter, QObject *parent)
    : IDisplacementSensor(parent), m_config(config), m_adapter(adapter)
{
    connect(m_adapter, &ModbusRtuAdapter::replyReceived,
            this, &ModbusDisplacementSensor::onAdapterReply);
}

void ModbusDisplacementSensor::zero()
{
    // Modbus 硬件清零：写寄存器 0x0800 = 0xAB56
    m_pendingZero = true;
    ModbusCommand cmd;
    cmd.priority = CommandPriority::User;
    cmd.isWrite = true;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = 0x0800;
    cmd.writeValues = {0xAB56};
    m_adapter->enqueueCommand(cmd);
}

void ModbusDisplacementSensor::requestDisplacement()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = 0x0000;
    cmd.readCount = 2;  // 32位有符号整型
    m_adapter->enqueueCommand(cmd);
}

void ModbusDisplacementSensor::onAdapterReply(quint8 slaveId, quint16 addr,
                                               QVector<quint16> values, qint64 timestampMs)
{
    Q_UNUSED(timestampMs)
    if (slaveId != m_config.slaveId) return;

    // 清零写命令的回包
    if (m_pendingZero && addr == 0x0800) {
        m_pendingZero = false;
        emit zeroComplete();
        return;
    }

    // 读位移数据（addr=0, count=2）
    if (addr == 0x0000 && values.size() >= 2) {
        qint32 rawVal = (static_cast<qint32>(values[0]) << 16) | values[1];
        if (m_config.reverseReading) rawVal = -rawVal;
        double displacement_mm = rawVal * 0.001;  // 原始值 × 0.001 = mm
        emit displacementRead(displacement_mm);
    }
}
