#include "ModbusRtuAdapter.h"
#include "experiment/ConfigManager.h"
#include <QModbusReply>
#include <QSerialPort>
#include <QDateTime>

ModbusRtuAdapter::ModbusRtuAdapter(QObject *parent) : QObject(parent)
{
    m_pollTimer = new QTimer(this);
    m_pollTimer->setTimerType(Qt::PreciseTimer);
    connect(m_pollTimer, &QTimer::timeout, this, &ModbusRtuAdapter::onPollTimerTimeout);
}

ModbusRtuAdapter::~ModbusRtuAdapter()
{
    abortAll();
    stopPolling();
    delete m_client;
    m_client = nullptr;
    // m_pollTimer 作为 this 的子对象，Qt 自动销毁
}

bool ModbusRtuAdapter::connectToDevice(const SerialPortConfig &serialCfg, const ModbusConfig &modbusCfg)
{
    // 防止重复连接
    if (m_client) {
        emit replyError(0, 0, "设备已连接，请先断开");
        return false;
    }

    m_timeoutMs = modbusCfg.timeoutMs;
    m_numberOfRetries = modbusCfg.numberOfRetries;

    // 直接在调用线程（主线程）中创建，QSerialPort 随之在此线程创建
    m_client = new QModbusRtuSerialClient();

    m_client->setConnectionParameter(QModbusDevice::SerialPortNameParameter, serialCfg.portName);
    m_client->setConnectionParameter(QModbusDevice::SerialBaudRateParameter, serialCfg.baudRate);
    m_client->setConnectionParameter(QModbusDevice::SerialDataBitsParameter, serialCfg.dataBits);
    m_client->setConnectionParameter(QModbusDevice::SerialStopBitsParameter, serialCfg.stopBits);

    QSerialPort::Parity parity = QSerialPort::NoParity;
    if (serialCfg.parity == "Even") parity = QSerialPort::EvenParity;
    else if (serialCfg.parity == "Odd") parity = QSerialPort::OddParity;
    m_client->setConnectionParameter(QModbusDevice::SerialParityParameter, parity);

    m_client->setTimeout(m_timeoutMs);
    m_client->setNumberOfRetries(m_numberOfRetries);

    if (!m_client->connectDevice()) {
        emit replyError(0, 0, QString("串口连接失败: %1").arg(m_client->errorString()));
        delete m_client;
        m_client = nullptr;
        return false;
    }

    return true;
}

void ModbusRtuAdapter::disconnectDevice()
{
    stopPolling();
    abortAll();

    if (m_client) {
        m_client->disconnectDevice();
        delete m_client;
        m_client = nullptr;
    }
}

bool ModbusRtuAdapter::isConnected() const
{
    return m_client && m_client->state() == QModbusDevice::ConnectedState;
}

void ModbusRtuAdapter::enqueueCommand(const ModbusCommand &cmd)
{
    // P0/P1 插入队首（保持优先级顺序），P2 追加队尾
    if (cmd.priority <= CommandPriority::User) {
        int idx = 0;
        for (int i = 0; i < m_commandQueue.size(); ++i) {
            if (m_commandQueue[i].priority <= cmd.priority) idx = i + 1;
            else break;
        }
        m_commandQueue.insert(idx, cmd);
    } else {
        m_commandQueue.enqueue(cmd);
    }
    if (!m_busy && !m_pollingActive) processNextCommand();
}

void ModbusRtuAdapter::enqueueEmergencyStop(quint8 slaveId1, quint8 slaveId2)
{
    abortAll();
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Emergency;
    cmd.isWrite = true;
    cmd.startAddress = 0x004E;
    cmd.writeValues = {ControlWord::emergencyCmd()};

    cmd.slaveId = slaveId1;
    m_commandQueue.enqueue(cmd);
    cmd.slaveId = slaveId2;
    m_commandQueue.enqueue(cmd);

    processNextCommand();
}

void ModbusRtuAdapter::abortAll()
{
    m_commandQueue.clear();
    m_busy = false;
}

void ModbusRtuAdapter::setPollingConfig(const QVector<PollTask> &tasks, int intervalMs)
{
    m_pollTasks = tasks;
    m_pollIntervalMs = qMax(intervalMs, 50);  // 20Hz 硬件保护上限
    m_pollIndex = 0;
}

void ModbusRtuAdapter::startPolling()
{
    m_pollingActive = true;
    m_pollTimer->start(m_pollIntervalMs);
}

void ModbusRtuAdapter::stopPolling()
{
    m_pollingActive = false;
    m_pollTimer->stop();
}

void ModbusRtuAdapter::onPollTimerTimeout()
{
    // 上一轮未完成 → 跳过本周期
    if (m_busy || m_pollTasks.isEmpty()) return;
    // 若有高优先级命令待处理，优先执行
    if (!m_commandQueue.isEmpty()) {
        processNextCommand();
        return;
    }
    const PollTask &t = m_pollTasks[m_pollIndex];
    sendReadRequest(t.slaveId, t.startAddress, t.count);
    m_pollIndex = (m_pollIndex + 1) % m_pollTasks.size();
}

void ModbusRtuAdapter::processNextCommand()
{
    if (m_busy || m_commandQueue.isEmpty()) return;
    m_busy = true;
    ModbusCommand cmd = m_commandQueue.dequeue();

    if (cmd.isWrite)
        sendWriteRequest(cmd.slaveId, cmd.startAddress, cmd.writeValues);
    else
        sendReadRequest(cmd.slaveId, cmd.startAddress, cmd.readCount);
}

void ModbusRtuAdapter::sendReadRequest(quint8 slaveId, quint16 startAddr, quint16 count)
{
    if (!m_client || m_client->state() != QModbusDevice::ConnectedState) { m_busy = false; return; }
    QModbusDataUnit unit(QModbusDataUnit::HoldingRegisters, startAddr, count);
    QModbusReply *reply = m_client->sendReadRequest(unit, slaveId);
    if (reply) {
        reply->setParent(this);
        connect(reply, &QModbusReply::finished, this, &ModbusRtuAdapter::onModbusReplyFinished);
    } else { m_busy = false; }
}

void ModbusRtuAdapter::sendWriteRequest(quint8 slaveId, quint16 startAddr, QVector<quint16> values)
{
    if (!m_client || m_client->state() != QModbusDevice::ConnectedState) { m_busy = false; return; }
    QModbusDataUnit unit(QModbusDataUnit::HoldingRegisters, startAddr, values.size());
    for (int i = 0; i < values.size(); ++i) unit.setValue(i, values[i]);
    QModbusReply *reply = m_client->sendWriteRequest(unit, slaveId);
    if (reply) {
        reply->setParent(this);
        connect(reply, &QModbusReply::finished, this, &ModbusRtuAdapter::onModbusReplyFinished);
    } else { m_busy = false; }
}

void ModbusRtuAdapter::onModbusReplyFinished()
{
    auto *reply = qobject_cast<QModbusReply *>(sender());
    if (!reply) { m_busy = false; return; }
    reply->deleteLater();

    qint64 ts = QDateTime::currentMSecsSinceEpoch();

    if (reply->error() == QModbusDevice::NoError) {
        m_consecutiveTimeouts = 0;
        const QModbusDataUnit unit = reply->result();
        QVector<quint16> values;
        for (uint i = 0; i < unit.valueCount(); ++i)
            values.append(unit.value(i));
        emit replyReceived(reply->serverAddress(), unit.startAddress(), values, ts);
    } else if (reply->error() == QModbusDevice::TimeoutError) {
        m_consecutiveTimeouts++;
        if (m_consecutiveTimeouts >= MAX_CONSECUTIVE_TIMEOUTS)
            emit busFault();
    }

    m_busy = false;
    // 继续处理队列
    if (!m_commandQueue.isEmpty()) processNextCommand();
}
