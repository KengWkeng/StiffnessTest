#include "ModbusDisplacementSensor.h"
#include "hal/ModbusRtuAdapter.h"
#include <QDateTime>
#include <QThread>
#include <QTimer>

ModbusDisplacementSensor::ModbusDisplacementSensor(const DisplacementSensorConfig &config,
                                                     ModbusRtuAdapter *adapter, QObject *parent)
    : IDisplacementSensor(parent), m_config(config), m_adapter(adapter), m_expiry(new QTimer(this))
{
    qRegisterMetaType<DisplacementSample>();
    m_clock.start();
    m_expiry->setSingleShot(true);
    m_expiry->setTimerType(Qt::PreciseTimer);
    connect(m_expiry, &QTimer::timeout, this, [this]{ invalidate("位移主机接收数据已过期"); });
    if (!adapter) return;
    connect(adapter, &ModbusRtuAdapter::replyReceived, this, &ModbusDisplacementSensor::onAdapterReply);
    connect(adapter, &ModbusRtuAdapter::replyError, this, [this](quint8 id, quint16 addr, QString error){
        if (id==m_config.slaveId && addr==ReadAddress) invalidate(error);
    });
    connect(adapter, &ModbusRtuAdapter::deviceTimeout, this, [this](quint8 id){
        if (id==m_config.slaveId) invalidate("位移设备超时");
    });
    connect(adapter, &ModbusRtuAdapter::busFault, this, [this]{ invalidate("Modbus总线故障"); });
    connect(adapter, &ModbusRtuAdapter::disconnected, this, [this]{ m_linkClosed=true;invalidate("Modbus已断开"); });
    connect(adapter, &QObject::destroyed, this, [this]{ m_linkClosed=true;invalidate("Modbus适配器已销毁"); });
}

void ModbusDisplacementSensor::zero()
{
    // 不提供旧0x0800写入，也不根据读回复假装清零成功。
    emit acquisitionError("新位移模块仅开放读取；拒绝硬件清零/写寄存器");
}

ModbusCommand ModbusDisplacementSensor::readCommand(quint8 slaveId)
{
    ModbusCommand cmd;
    cmd.priority=CommandPriority::Poll;
    cmd.slaveId=slaveId;
    cmd.startAddress=ReadAddress;
    cmd.readCount=RegisterCount;
    cmd.isWrite=false;
    return cmd;
}

void ModbusDisplacementSensor::requestDisplacement()
{
    Q_ASSERT(QThread::currentThread()==thread());
    QString error;
    if (!m_config.ready(error) || !m_adapter || m_linkClosed) {
        invalidate(error.isEmpty()?QString("Modbus适配器不可用"):error);
        return;
    }
    const auto cmd=readCommand(static_cast<quint8>(m_config.slaveId));
    // 仍进入原队列；若适配器在另一非RT线程，不跨线程直接操作其QQueue。
    QMetaObject::invokeMethod(m_adapter.data(), [adapter=m_adapter,cmd]{
        if (adapter) adapter->enqueueCommand(cmd);
    }, Qt::AutoConnection);
}

bool ModbusDisplacementSensor::decodeRegisters(const QVector<quint16> &words, bool reverse,
                                                qint32 &raw, double &millimetres)
{
    if (words.size()!=RegisterCount) return false;
    // 手册正负示例确认ABCD：高字在前；先无符号拼接，再在64位域解释补码。
    const quint32 bits=(quint32(words[0])<<16) | quint32(words[1]);
    const qint64 signedValue=(bits & 0x80000000u)?qint64(bits)-0x100000000LL:qint64(bits);
    raw=static_cast<qint32>(signedValue);
    millimetres=double(raw)*0.0001; // 100nm=0.1um=0.0001mm。
    if (reverse) millimetres=-millimetres; // 不对INT32_MIN做有符号整数取负。
    return true;
}

void ModbusDisplacementSensor::onAdapterReply(quint8 slaveId, quint16 addr,
                                               QVector<quint16> values, qint64 timestampMs)
{
    if (slaveId!=m_config.slaveId || addr!=ReadAddress) return;
    QString error;
    if (m_linkClosed || !m_adapter) {invalidate("断开的位移设备拒绝迟到回复；重连需重建实例");return;}
    if (!m_config.ready(error)) {invalidate(error);return;}
    qint32 raw;double value;
    if (!decodeRegisters(values,m_config.reverseReading,raw,value)) {
        invalidate("位移响应必须恰好包含两个保持寄存器");return;
    }
    const qint64 now=QDateTime::currentMSecsSinceEpoch();
    if (timestampMs<=0 || timestampMs<=m_sample.hostTimestampMs || timestampMs>now ||
        now-timestampMs>=m_config.maxSampleAgeMs) {
        invalidate("位移主机时间戳过期/重复/逆序/未来；不重发缓存值");return;
    }
    m_sample.valid=true;m_sample.rawCounts=raw;m_sample.value_mm=value;
    ++m_sample.sequence;m_sample.hostTimestampMs=timestampMs;
    m_sample.hostReceiveMonotonicMs=m_clock.elapsed()-(now-timestampMs);
    m_sample.status="主机接收有效，物理采样时间/标定状态未知；禁止作为RT反馈";
    m_expiry->start(m_config.maxSampleAgeMs-int(now-timestampMs));
    emit sampleChanged(m_sample);
    emit displacementRead(value);
}

DisplacementSample ModbusDisplacementSensor::snapshot() const
{
    Q_ASSERT(QThread::currentThread()==thread());
    auto sample=m_sample;
    // 即便事件循环暂未调度过期回调，读取时仍按单调时钟拒绝旧值。
    if (sample.valid && m_clock.elapsed()-sample.hostReceiveMonotonicMs>=m_config.maxSampleAgeMs) {
        sample.valid=false;sample.rawCounts=0;
        sample.value_mm=std::numeric_limits<double>::quiet_NaN();sample.status="位移主机接收数据已过期";
    }
    return sample;
}

void ModbusDisplacementSensor::invalidate(const QString &reason)
{
    m_expiry->stop();m_sample.valid=false;m_sample.rawCounts=0;
    m_sample.value_mm=std::numeric_limits<double>::quiet_NaN();m_sample.status=reason;
    emit sampleChanged(m_sample);
    emit acquisitionError(reason);
}
