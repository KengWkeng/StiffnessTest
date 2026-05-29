#include "ModbusMotor.h"
#include "hal/ModbusRtuAdapter.h"

ModbusMotor::ModbusMotor(const MotorConfig &config, ModbusRtuAdapter *adapter, QObject *parent)
    : IMotor(parent), m_config(config), m_adapter(adapter)
{
    // 监听 Adapter 回复，按 slaveId 筛选本电机
    connect(m_adapter, &ModbusRtuAdapter::replyReceived,
            this, &ModbusMotor::onAdapterReply);
}

void ModbusMotor::initialize()
{
    // Step 1: 设置默认方向 PA_022
    sendUserWrite(MotorRegs::PA_022_DIRECTION, m_config.defaultDirection);
    // Step 2: 设置默认速度 PA_036
    sendUserWrite(MotorRegs::PA_036_SPEED, m_config.defaultSpeed);
    // Step 3: 设置限位停车 = 强制急停 PA_024
    sendUserWrite(MotorRegs::PA_024_LIMIT_STOP, 1);
}

void ModbusMotor::moveToPosition(double target_mm, quint16 speed, bool relative)
{
    qint32 pulses = static_cast<qint32>(m_config.mmToPulses(target_mm));
    quint16 h = static_cast<quint16>((pulses >> 16) & 0xFFFF);
    quint16 l = static_cast<quint16>(pulses & 0xFFFF);

    // 写定位目标 PA_037/038（高16位 + 低16位，连续寄存器批量写）
    sendUserWrite(MotorRegs::PA_037_TARGET_H, {h, l});
    // 写速度 PA_036
    sendUserWrite(MotorRegs::PA_036_SPEED, speed);
    // 写控制字启动定位（Bit0=1定位控制 + Bit1=1绝对位置）
    quint16 ctrl = ControlWord::positioningStart();
    if (relative) ctrl &= ~ControlWord::ABSOLUTE;  // 相对模式: 清除Bit1
    sendUserWrite(MotorRegs::PA_04E_CONTROL, ctrl);

    // 重置边沿检测，防止旧到位状态触发 targetReached
    m_lastTargetReached = false;
}

void ModbusMotor::stop()
{
    sendUserWrite(MotorRegs::PA_04E_CONTROL, ControlWord::stopCmd());
    emit stopped();
}

void ModbusMotor::emergencyStop()
{
    sendUserWrite(MotorRegs::PA_04E_CONTROL, ControlWord::emergencyCmd());
    emit emergencyStopped();
}

void ModbusMotor::clearEmergency()
{
    sendUserWrite(MotorRegs::PA_04E_CONTROL, 0x0000);
}

void ModbusMotor::setZero()
{
    // 启动设置零点状态机
    m_zeroStep = ZeroStep::WriteHomingMode;
    advanceZeroSequence();
}

void ModbusMotor::advanceZeroSequence()
{
    switch (m_zeroStep) {
    case ZeroStep::WriteHomingMode:
        // 4a. 写回零方式 = 35（当前位置为原点）
        sendUserWrite(MotorRegs::PA_040_HOMING, 35);
        break;
    case ZeroStep::TriggerHoming:
        // 4b. 触发回零（Bit4 上升沿）
        sendUserWrite(MotorRegs::PA_04E_CONTROL, ControlWord::homingStart());
        break;
    case ZeroStep::WaitComplete:
        // 4c. 等待回零完成 — 由轮询回调中的状态检测驱动
        break;
    case ZeroStep::WriteSoftLimitFwd: {
        // 4d. 写正向软限位
        qint32 p = static_cast<qint32>(m_config.mmToPulses(m_config.softLimitForward_mm));
        sendUserWrite(MotorRegs::PA_046_FWD_LIMIT_H,
                      {static_cast<quint16>(p >> 16), static_cast<quint16>(p & 0xFFFF)});
        break;
    }
    case ZeroStep::WriteSoftLimitRev: {
        // 4e. 写负向软限位
        qint32 p = static_cast<qint32>(m_config.mmToPulses(m_config.softLimitReverse_mm));
        sendUserWrite(MotorRegs::PA_048_REV_LIMIT_H,
                      {static_cast<quint16>(p >> 16), static_cast<quint16>(p & 0xFFFF)});
        break;
    }
    case ZeroStep::EnableSoftLimits:
        // 4f. 使能软限位
        sendUserWrite(MotorRegs::PA_025_SOFT_ENABLE, 1);
        break;
    case ZeroStep::Done:
        m_zeroStep = ZeroStep::Idle;
        emit zeroSetComplete();
        return;
    default:
        break;
    }
}

void ModbusMotor::requestStatus()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = MotorRegs::PA_004_STATUS;
    cmd.readCount = 2;  // 批量读 PA_004 + PA_005
    m_adapter->enqueueCommand(cmd);
}

void ModbusMotor::requestPosition()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = MotorRegs::PA_008_CURPOS_H;
    cmd.readCount = 3;  // 批量读 PA_008 + PA_009 + PA_00A
    m_adapter->enqueueCommand(cmd);
}

void ModbusMotor::requestSpeed()
{
    // 速度已包含在 requestPosition 的批量读中（PA_00A 在 count=3 内）
    requestPosition();
}

void ModbusMotor::onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs)
{
    Q_UNUSED(timestampMs)
    if (slaveId != m_config.slaveId) return;

    // === 批量读 PA_004+PA_005 → 状态 + 报警 ===
    if (addr == MotorRegs::PA_004_STATUS && values.size() >= 1) {
        MotorStatus st = MotorStatus::fromUInt16(values[0]);
        emit statusChanged(st);

        // 检测故障
        if (st.fault && values.size() >= 2)
            emit faultOccurred(values[1]);

        // setZero() 状态机第3步：检测回零完成
        if (m_zeroStep == ZeroStep::WaitComplete && st.homingComplete) {
            m_zeroStep = ZeroStep::WriteSoftLimitFwd;
            advanceZeroSequence();
        }

        // 到位检测（Bit0=1且Bit2=0），边沿触发防止每轮轮询重复发射
        bool reached = isTargetReached(values[0]);
        if (reached && !m_lastTargetReached)
            emit targetReached();
        m_lastTargetReached = reached;
    }

    // === 批量读 PA_008+PA_009+PA_00A → 位置 + 速度 ===
    if (addr == MotorRegs::PA_008_CURPOS_H && values.size() >= 3) {
        qint32 pos = (static_cast<qint32>(values[0]) << 16) | values[1];
        emit positionChanged(m_config.pulsesToMm(pos));
        emit speedChanged(static_cast<qint16>(values[2]));
    }

    // === setZero 状态机推进（写命令的回包） ===
    if (m_zeroStep != ZeroStep::Idle && m_zeroStep != ZeroStep::WaitComplete
        && m_zeroStep != ZeroStep::Done) {
        if (m_zeroStep == ZeroStep::WriteHomingMode && addr == MotorRegs::PA_040_HOMING) {
            m_zeroStep = ZeroStep::TriggerHoming; advanceZeroSequence();
        } else if (m_zeroStep == ZeroStep::TriggerHoming && addr == MotorRegs::PA_04E_CONTROL) {
            m_zeroStep = ZeroStep::WaitComplete;
        } else if (m_zeroStep == ZeroStep::WriteSoftLimitFwd && addr == MotorRegs::PA_046_FWD_LIMIT_H) {
            m_zeroStep = ZeroStep::WriteSoftLimitRev; advanceZeroSequence();
        } else if (m_zeroStep == ZeroStep::WriteSoftLimitRev && addr == MotorRegs::PA_048_REV_LIMIT_H) {
            m_zeroStep = ZeroStep::EnableSoftLimits; advanceZeroSequence();
        } else if (m_zeroStep == ZeroStep::EnableSoftLimits && addr == MotorRegs::PA_025_SOFT_ENABLE) {
            m_zeroStep = ZeroStep::Done; advanceZeroSequence();
        }
    }
}

void ModbusMotor::sendUserWrite(quint16 addr, quint16 value)
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::User;
    cmd.isWrite = true;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = addr;
    cmd.writeValues = {value};
    m_adapter->enqueueCommand(cmd);
}

void ModbusMotor::sendUserWrite(quint16 addr, QVector<quint16> values)
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::User;
    cmd.isWrite = true;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = addr;
    cmd.writeValues = values;
    m_adapter->enqueueCommand(cmd);
}
