#include "ModbusLoadCell.h"
#include "hal/ModbusRtuAdapter.h"

ModbusLoadCell::ModbusLoadCell(const LoadCellConfig &config, ModbusRtuAdapter *adapter, QObject *parent)
    : ILoadCell(parent), m_config(config), m_adapter(adapter)
{
    connect(m_adapter, &ModbusRtuAdapter::replyReceived,
            this, &ModbusLoadCell::onAdapterReply);
}

void ModbusLoadCell::setZero()
{
    // 软件置零：先触发一次读取，在回调中记录偏移
    m_pendingZero = true;
    requestForce();
}

void ModbusLoadCell::requestForce()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = 0x0000;
    cmd.readCount = 4;  // 批量读 4 个寄存器（两通道）
    m_adapter->enqueueCommand(cmd);
}

void ModbusLoadCell::onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs)
{
    Q_UNUSED(timestampMs)
    if (slaveId != m_config.slaveId || addr != 0x0000 || values.size() < 4) return;

    // 解析两通道原始值（32-bit 有符号整型）
    qint32 raw1 = (static_cast<qint32>(values[0]) << 16) | values[1];
    qint32 raw2 = (static_cast<qint32>(values[2]) << 16) | values[3];

    // 反转处理
    if (m_config.reverseCh1) raw1 = -raw1;
    if (m_config.reverseCh2) raw2 = -raw2;

    // 软件置零模式：记录当前原始值为偏移量
    if (m_pendingZero) {
        m_zeroCh1 = raw1;
        m_zeroCh2 = raw2;
        m_pendingZero = false;
        emit forceRead(raw1, raw2, 0, 0);  // 置零后显示值为0
        return;
    }

    // 过载检测（用原始值绝对值，不受软件零点影响）
    if (qAbs(raw1) > m_config.rawAlarmLimit) {
        emit overloadAlarm(1, raw1);
        return;
    }
    if (qAbs(raw2) > m_config.rawAlarmLimit) {
        emit overloadAlarm(2, raw2);
        return;
    }

    // 正常输出：原始值 + 显示值（减去偏移）
    emit forceRead(raw1, raw2, raw1 - m_zeroCh1, raw2 - m_zeroCh2);
}
