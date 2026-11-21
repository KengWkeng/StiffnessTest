#include "ModbusDisplacementSensor.h"
#include "DisplacementModbusProtocol.h"
#include "hal/ModbusRtuAdapter.h"

ModbusDisplacementSensor::ModbusDisplacementSensor(const DisplacementSensorConfig &config,
                                                     ModbusRtuAdapter *adapter, QObject *parent)
    : IDisplacementSensor(parent), m_config(config), m_adapter(adapter)
{
    connect(m_adapter, &ModbusRtuAdapter::replyReceived,
            this, &ModbusDisplacementSensor::onAdapterReply);
    // 适配器目前主要在连接失败时发出 replyError；在途超时走 deviceTimeout。
    // 两者都接上，避免清零等待被挂起。
    connect(m_adapter, &ModbusRtuAdapter::replyError,
            this, &ModbusDisplacementSensor::onAdapterError);
    connect(m_adapter, &ModbusRtuAdapter::deviceTimeout,
            this, &ModbusDisplacementSensor::onAdapterDeviceTimeout);
}

void ModbusDisplacementSensor::zero()
{
    m_pendingZero = true;
    ModbusCommand cmd;
    cmd.priority = CommandPriority::User;
    cmd.isWrite = true;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = displacement_modbus::kZeroRegister;
    cmd.writeValues = {displacement_modbus::kZeroValue};
    m_adapter->enqueueCommand(cmd);
}

void ModbusDisplacementSensor::requestDisplacement()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = displacement_modbus::kDisplacementRegister;
    cmd.readCount = displacement_modbus::kDisplacementRegisterCount;
    m_adapter->enqueueCommand(cmd);
}

void ModbusDisplacementSensor::onAdapterReply(quint8 slaveId, quint16 addr,
                                               QVector<quint16> values, qint64 timestampMs)
{
    if (slaveId != m_config.slaveId) return;

    if (m_pendingZero && displacement_modbus::isZeroWriteEcho(
            addr, values.constData(), static_cast<std::size_t>(values.size()))) {
        m_pendingZero = false;
        emit zeroComplete();
        return;
    }

    if (addr != displacement_modbus::kDisplacementRegister)
        return;

    const auto decoded = displacement_modbus::decodeDisplacementMm(
        values.constData(), static_cast<std::size_t>(values.size()));
    ++m_sampleSeq;
    if (!decoded.ok) {
        emit displacementSample(0.0, timestampMs, m_sampleSeq, false);
        reportFailure(QString::fromUtf8(decoded.error ? decoded.error : "decode failed"), false);
        return;
    }

    double displacement_mm = decoded.value_mm;
    if (m_config.reverseReading)
        displacement_mm = -displacement_mm;
    emit displacementSample(displacement_mm, timestampMs, m_sampleSeq, true);
    emit displacementRead(displacement_mm);
}

void ModbusDisplacementSensor::onAdapterError(quint8 slaveId, quint16 addr, const QString &error)
{
    Q_UNUSED(addr)
    if (slaveId != 0 && slaveId != m_config.slaveId) return;
    if (slaveId == 0 && !m_pendingZero) return;
    reportFailure(error.isEmpty() ? QStringLiteral("adapter error") : error, m_pendingZero);
}

void ModbusDisplacementSensor::onAdapterDeviceTimeout(quint8 slaveId)
{
    if (slaveId != m_config.slaveId) return;
    // 假设 H2：说明书未给超时，沿用适配器的设备超时信号。
    reportFailure(QStringLiteral("device timeout"), m_pendingZero);
}

void ModbusDisplacementSensor::reportFailure(const QString &reason, bool duringZero)
{
    if (duringZero)
        m_pendingZero = false;
    emit communicationFailed(duringZero
                                 ? QStringLiteral("zero failed: %1").arg(reason)
                                 : reason);
}

