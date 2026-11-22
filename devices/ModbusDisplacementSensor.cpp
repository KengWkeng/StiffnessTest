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
    // 手册清零：功能码 0x06，寄存器 0x0036 = 1
    m_pendingZero = true;
    ModbusCommand cmd;
    cmd.priority = CommandPriority::User;
    cmd.isWrite = true;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = 0x0036;
    cmd.writeValues = {0x0001};
    QMetaObject::invokeMethod(m_adapter, [this, cmd]() { m_adapter->enqueueCommand(cmd); }, Qt::QueuedConnection);
}

void ModbusDisplacementSensor::requestDisplacement()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = 0x0037;
    cmd.readCount = 2;
    QMetaObject::invokeMethod(m_adapter, [this, cmd]() { m_adapter->enqueueCommand(cmd); }, Qt::QueuedConnection);
}

void ModbusDisplacementSensor::onAdapterReply(quint8 slaveId, quint16 addr,
                                               QVector<quint16> values, qint64 timestampMs)
{
    Q_UNUSED(timestampMs)
    if (slaveId != m_config.slaveId) return;

    // 清零写命令的回包
    if (m_pendingZero && addr == 0x0036) {
        m_pendingZero = false;
        emit zeroComplete();
        return;
    }

    // 读位移数据（addr=0, count=2）
    if (addr == 0x0037 && values.size() >= 2) {
        qint32 rawVal = (static_cast<qint32>(values[0]) << 16) | values[1];
        if (m_config.reverseReading) rawVal = -rawVal;
        // 手册示例 raw/10000 与 0.1 µm/计数一致，单位名原文未写出，这里按推导毫米。
        double displacement_mm = rawVal / 10000.0;
        emit displacementRead(displacement_mm);
    }
}
