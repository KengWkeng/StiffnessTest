#include "ModbusRtuAdapter.h"
#include "experiment/ConfigManager.h"
#include <QModbusReply>
#include <QSerialPort>
#include <QDateTime>

static const int ACTUAL_TIMEOUT_MS = 200;
static const int ACTUAL_RETRIES = 1;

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

    if (!m_timeoutPinned) {
        m_timeoutMs = ACTUAL_TIMEOUT_MS;
        m_numberOfRetries = ACTUAL_RETRIES;
    }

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
    if (!m_busy) processNextCommand();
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

    if (!m_busy) processNextCommand();
    // m_busy=true 时，在途请求的 onModbusReplyFinished 会自动处理队列中的急停命令
}

void ModbusRtuAdapter::abortAll()
{
    m_commandQueue.clear();
    m_inFullPollBurst = false;
    m_pollBurstIndex = 0;
    // 不重置 m_busy：让当前在途请求自然完成，
    // onModbusReplyFinished 会自动处理队列中的急停命令
}

void ModbusRtuAdapter::setIoTimeout(int timeoutMs, int retries)
{
    if (timeoutMs < 20) timeoutMs = 20;
    if (timeoutMs > 5000) timeoutMs = 5000;
    if (retries < 0) retries = 0;
    if (retries > 5) retries = 5;
    m_timeoutMs = timeoutMs;
    m_numberOfRetries = retries;
    m_timeoutPinned = true;
    if (m_client) {
        m_client->setTimeout(timeoutMs);
        m_client->setNumberOfRetries(retries);
    }
}

void ModbusRtuAdapter::setPollingConfig(const QVector<PollTask> &tasks, int intervalMs)
{
    m_pollTasks = tasks;
    m_pollIntervalMs = qMax(intervalMs, 50);  // 20Hz 硬件保护上限
    m_pollIndex = 0;
    m_inFullPollBurst = false;
    m_pollBurstIndex = 0;
}

void ModbusRtuAdapter::startPolling()
{
    m_pollingActive = true;
    m_pollTimer->start(m_pollIntervalMs);
}

void ModbusRtuAdapter::stopPolling()
{
    m_pollingActive = false;
    m_inFullPollBurst = false;
    m_pollBurstIndex = 0;
    m_pollTimer->stop();
}

void ModbusRtuAdapter::onPollTimerTimeout()
{
    // 总线忙或上一轮 burst 未完成 → 跳过本周期（自然限速）
    if (m_busy || m_pollTasks.isEmpty()) return;

    // 有高优先级命令 → 插队执行一条，但不打断轮询 burst
    if (!m_commandQueue.isEmpty()) {
        processNextCommand();
        return;
    }

    // 启动一个完整的全量轮询 burst
    if (!m_inFullPollBurst) {
        m_inFullPollBurst = true;
        m_pollBurstIndex = 0;
        m_busy = true;
        sendNextPollInBurst();
    }
}

void ModbusRtuAdapter::sendNextPollInBurst()
{
    if (m_pollBurstIndex >= m_pollTasks.size()) {
        m_inFullPollBurst = false;
        m_busy = false;
        return;
    }

    m_busy = true;
    const PollTask &t = m_pollTasks[m_pollBurstIndex];
    sendReadRequest(t.slaveId, t.startAddress, t.count);
    m_pollBurstIndex++;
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
    m_currentRequestSlaveId = slaveId;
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
    m_currentRequestSlaveId = slaveId;
    QModbusDataUnit unit(QModbusDataUnit::HoldingRegisters, startAddr, values.size());
    for (int i = 0; i < values.size(); ++i) unit.setValue(i, values[i]);
    QModbusReply *reply = m_client->sendWriteRequest(unit, slaveId);
    if (reply) {
        reply->setParent(this);
        connect(reply, &QModbusReply::finished, this, &ModbusRtuAdapter::onModbusReplyFinished);
    } else { m_busy = false; }
}

void ModbusRtuAdapter::recordSlaveTimeout(quint8 slaveId)
{
    int cnt = m_slaveTimeouts.value(slaveId, 0) + 1;
    m_slaveTimeouts[slaveId] = cnt;
    if (cnt >= SLAVE_TIMEOUT_THRESHOLD && !m_slaveOffline.value(slaveId, false)) {
        m_slaveOffline[slaveId] = true;
        emit deviceTimeout(slaveId);
    }
}

void ModbusRtuAdapter::recordSlaveSuccess(quint8 slaveId)
{
    if (m_slaveTimeouts.value(slaveId, 0) > 0) {
        m_slaveTimeouts[slaveId] = 0;
        if (m_slaveOffline.value(slaveId, false)) {
            m_slaveOffline[slaveId] = false;
            emit deviceRecovered(slaveId);
        }
    }
}

void ModbusRtuAdapter::onModbusReplyFinished()
{
    auto *reply = qobject_cast<QModbusReply *>(sender());
    if (!reply) { m_busy = false; return; }
    reply->deleteLater();

    qint64 ts = QDateTime::currentMSecsSinceEpoch();
    quint8 slaveId = reply->serverAddress();

    if (reply->error() == QModbusDevice::NoError) {
        m_consecutiveTimeouts = 0;
        recordSlaveSuccess(slaveId);
        const QModbusDataUnit unit = reply->result();
        QVector<quint16> values;
        for (uint i = 0; i < unit.valueCount(); ++i)
            values.append(unit.value(i));
        emit replyReceived(slaveId, unit.startAddress(), values, ts);
    } else {
        // TimeoutError / ProtocolError / ReplyAbortedError 等所有失败都计入超时
        recordSlaveTimeout(slaveId);
        if (reply->error() == QModbusDevice::TimeoutError) {
            m_consecutiveTimeouts++;
            if (m_consecutiveTimeouts >= MAX_CONSECUTIVE_TIMEOUTS)
                emit busFault();
        }
    }

    m_busy = false;
    if (m_frameGapMs > 0) {
        QTimer::singleShot(m_frameGapMs, this, [this]() {
            if (!m_commandQueue.isEmpty()) {
                processNextCommand();
                return;
            }
            if (m_inFullPollBurst) sendNextPollInBurst();
        });
        return;
    }

    // 1. 优先处理高优先级命令
    if (!m_commandQueue.isEmpty()) {
        processNextCommand();
        return;
    }

    // 2. 如果正在全量 burst 中 → 立即链式发送下一个任务
    if (m_inFullPollBurst) {
        sendNextPollInBurst();
        return;
    }

    // 3. 否则闲置，等待下一次 timer tick
}
