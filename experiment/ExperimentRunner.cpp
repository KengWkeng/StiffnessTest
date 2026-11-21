#include "ExperimentRunner.h"
#include "ConfigManager.h"
#include "hal/ModbusRtuAdapter.h"
#include "devices/IMotor.h"
#include "devices/ModbusMotor.h"
#include "devices/ILoadCell.h"
#include "devices/ModbusLoadCell.h"
#include "devices/IDisplacementSensor.h"
#include "devices/ModbusDisplacementSensor.h"
#include "devices/DisplacementModbusProtocol.h"
#include "MotorCoordinator.h"
#include "DataRecorder.h"
#include <QThread>
#include <cmath>

ExperimentRunner::ExperimentRunner(ConfigManager *config, QObject *parent)
    : QObject(parent), m_config(config)
{
    m_coordinator = new MotorCoordinator(this);

    // DataRecorder 运行在独立线程（Thread 3），线程手动管理生命周期
    m_recorder = new DataRecorder();
    m_recorderThread = new QThread();  // 不绑定 parent，手动管理
    m_recorder->moveToThread(m_recorderThread);
    m_recorderThread->start();

    // 停留定时器
    connect(&m_dwellTimer, &QTimer::timeout, this, &ExperimentRunner::onDwellTimerTimeout);
    m_dwellTimer.setSingleShot(true);
    m_monoClock.start();
}

ExperimentRunner::~ExperimentRunner()
{
    stopExperiment();

    // 安全停止 DataRecorder 线程：先关文件 → 再退出线程 → 最后删除
    if (m_recorder && m_recorderThread) {
        QMetaObject::invokeMethod(m_recorder, "closeFile", Qt::BlockingQueuedConnection);
        m_recorderThread->quit();
        if (!m_recorderThread->wait(3000)) {
            m_recorderThread->terminate();
            m_recorderThread->wait(1000);
        }
        delete m_recorderThread;
        m_recorderThread = nullptr;
    }
}

bool ExperimentRunner::initialize(ModbusRtuAdapter *adapter)
{
    m_adapter = adapter;
    auto presence = m_config->devicePresence();

    // === 创建电机实例 ===
    // Motor_Left → 槽位0，Motor_Right → 槽位1，其余按数组顺序追加
    {
        IMotor *motorLeft = nullptr;
        IMotor *motorRight = nullptr;
        QVector<IMotor*> otherMotors;
        for (const auto &cfg : m_config->motorConfigs()) {
            auto *motor = new ModbusMotor(cfg, adapter);
            motor->initialize();
            if (cfg.name == "Motor_Left")
                motorLeft = motor;
            else if (cfg.name == "Motor_Right")
                motorRight = motor;
            else
                otherMotors.append(motor);
        }
        if (motorLeft)  m_motorPtrs.append(motorLeft);
        if (motorRight) m_motorPtrs.append(motorRight);
        for (int i = 0; i < otherMotors.size(); ++i)
            m_motorPtrs.append(otherMotors[i]);
    }
    m_coordinator->setMotors(m_motorPtrs);

    // 初始化位置缓存
    m_lastMotorPositions.resize(m_motorPtrs.size());
    m_lastMotorPositions.fill(0.0);

    // === 创建力传感器实例 ===
    if (presence.hasLoadCell) {
        m_loadCell = new ModbusLoadCell(m_config->loadCellConfig(), adapter);
        connect(m_loadCell, &ILoadCell::forceRead, this,
                [this](double r1, double r2, double d1, double d2) {
                    m_cachedForce1 = d1;
                    m_cachedForce2 = d2;
                    ingestForceSamples(d1, d2);
                    emit loadCellUpdated(r1, r2, d1, d2);
                });
        connect(m_loadCell, &ILoadCell::overloadAlarm, this,
                &ExperimentRunner::onLoadCellOverload);
    }

    // === 创建位移传感器实例 ===
    // DisplacementSensor_1 → 槽位0，DisplacementSensor_2 → 槽位1，其余按数组顺序追加
    {
        ModbusDisplacementSensor *disp1 = nullptr;
        ModbusDisplacementSensor *disp2 = nullptr;
        QVector<ModbusDisplacementSensor*> otherDisp;
        for (const auto &cfg : m_config->displacementSensorConfigs()) {
            auto *disp = new ModbusDisplacementSensor(cfg, adapter);
            if (cfg.name == "DisplacementSensor_1")
                disp1 = disp;
            else if (cfg.name == "DisplacementSensor_2")
                disp2 = disp;
            else
                otherDisp.append(disp);
        }

        auto connectDisp = [this](ModbusDisplacementSensor *disp, int idx) {
            m_dispPtrs.append(disp);
            connect(disp, &IDisplacementSensor::displacementRead, this,
                    [this, idx](double v) {
                        if (idx == 0)      m_cachedDispSensor1 = v;
                        else if (idx == 1) m_cachedDispSensor2 = v;
                        emit displacementUpdated(idx, v);
                    });
            connect(disp, &IDisplacementSensor::displacementSample, this,
                    [this, idx](double v, qint64 receiveTimeMs, quint64 seq, bool valid) {
                        ingestDisplacementSample(idx, v, receiveTimeMs, seq, valid);
                    });
            // 适配器的 deviceTimeout 已映射为 deviceOffline，这里去掉纯超时以免重复告警。
            connect(disp, &IDisplacementSensor::communicationFailed, this,
                    [this](const QString &reason) {
                        if (reason.contains(QStringLiteral("timeout"), Qt::CaseInsensitive))
                            return;
                        emit errorOccurred(reason);
                    });
        };

        if (disp1) connectDisp(disp1, 0);
        if (disp2) connectDisp(disp2, 1);
        int nextIdx = 2;
        for (int i = 0; i < otherDisp.size(); ++i)
            connectDisp(otherDisp[i], nextIdx++);
    }

    // === 连接电机信号 ===
    for (int i = 0; i < m_motorPtrs.size(); ++i) {
        auto *motor = m_motorPtrs[i];
        connect(motor, &IMotor::statusChanged, this,
                [this, i](MotorStatus s) {
                    emit motorStatusUpdated(i, s);
                    // 急停确认：轮询检测到电机停止后，确认该电机已停
                    if (m_emergencyStopPending && !s.running && !s.fault) {
                        m_emergencyMotorsConfirmed.insert(i);
                        if (m_emergencyMotorsConfirmed.size() >= m_motorPtrs.size()) {
                            m_emergencyStopPending = false;
                            m_emergencyMotorsConfirmed.clear();
                            onEmergencyStopConfirmed();
                        }
                    }
                });
        connect(motor, &IMotor::positionChanged, this,
                [this, i](double p) {
                    if (m_lastMotorPositions.size() <= i)
                        m_lastMotorPositions.resize(i + 1);
                    m_lastMotorPositions[i] = p;
                    emit motorPositionUpdated(i, p);
                });
        connect(motor, &IMotor::faultOccurred, this,
                [this](int code) {
                    emit errorOccurred(QString("电机故障, 报警码: %1").arg(code));
                });
    }

    // === 连接 MotorCoordinator 信号 ===
    connect(m_coordinator, &MotorCoordinator::bothTargetReached,
            this, &ExperimentRunner::onMotorTargetReached);
    connect(m_coordinator, &MotorCoordinator::zeroSetComplete, this, [this]() {
        m_zeroSet = true;
        m_hasEverSetZero = true;   // 标记：程序运行期间至少设置过一次零点
        emit zeroSetComplete();
    });
    connect(m_coordinator, &MotorCoordinator::syncFault, this, [this]() {
        emit errorOccurred("电机同步故障");
    });

    // 构建设备名映射 + 连接离线信号
    buildDeviceNameMap();
    connect(m_adapter, &ModbusRtuAdapter::deviceTimeout,
            this, &ExperimentRunner::onAdapterDeviceTimeout);
    connect(m_adapter, &ModbusRtuAdapter::deviceRecovered,
            this, &ExperimentRunner::onAdapterDeviceRecovered);

    // 构建轮询列表并启动
    buildPollingList();
    startPolling();
    setState(ExperimentState::Prep);
    return true;
}

void ExperimentRunner::buildDeviceNameMap()
{
    m_slaveToNames.clear();
    for (const auto &cfg : m_config->motorConfigs())
        m_slaveToNames[static_cast<quint8>(cfg.slaveId)].append(cfg.name);
    if (m_config->devicePresence().hasLoadCell) {
        auto id = static_cast<quint8>(m_config->loadCellConfig().slaveId);
        m_slaveToNames[id].append("力传感器");
    }
    for (const auto &cfg : m_config->displacementSensorConfigs())
        m_slaveToNames[static_cast<quint8>(cfg.slaveId)].append(cfg.name);
}

void ExperimentRunner::onAdapterDeviceTimeout(quint8 slaveId)
{
    m_offlineSlaves.insert(slaveId);
    const auto &names = m_slaveToNames.value(slaveId);
    QString label = names.isEmpty() ? QString("从机 %1").arg(slaveId) : names.join("/");
    emit deviceOffline(label, slaveId);
    emitAllOnlineState();
}

void ExperimentRunner::onAdapterDeviceRecovered(quint8 slaveId)
{
    m_offlineSlaves.remove(slaveId);
    const auto &names = m_slaveToNames.value(slaveId);
    QString label = names.isEmpty() ? QString("从机 %1").arg(slaveId) : names.join("/");
    emit deviceOnline(label, slaveId);
    emitAllOnlineState();
}

void ExperimentRunner::emitAllOnlineState()
{
    emit allDevicesOnlineChanged(m_offlineSlaves.isEmpty());
}

void ExperimentRunner::buildPollingList()
{
    QVector<PollTask> tasks;
    for (const auto &cfg : m_config->motorConfigs()) {
        tasks.append({static_cast<quint8>(cfg.slaveId), 0x0004, 2});  // status+alarm
        tasks.append({static_cast<quint8>(cfg.slaveId), 0x0008, 3});  // pos+speed
    }
    if (m_config->devicePresence().hasLoadCell)
        tasks.append({static_cast<quint8>(m_config->loadCellConfig().slaveId), 0x0000, 4});
    for (const auto &cfg : m_config->displacementSensorConfigs())
        tasks.append({static_cast<quint8>(cfg.slaveId),
                       displacement_modbus::kDisplacementRegister,
                       displacement_modbus::kDisplacementRegisterCount});

    m_adapter->setPollingConfig(tasks, m_config->modbusConfig().pollingIntervalMs);
}

void ExperimentRunner::startPolling()
{
    m_adapter->startPolling();
}

void ExperimentRunner::setState(ExperimentState s)
{
    m_state = s;
    emit stateChanged(s);
}

// ==================== 模式切换 ====================

void ExperimentRunner::enterManualTest()
{
    if (!m_zeroSet) return;
    setState(ExperimentState::ManualTest);
}

void ExperimentRunner::enterAutoTest()
{
    if (!m_zeroSet) return;
    setState(ExperimentState::AutoTest);
}

void ExperimentRunner::returnToPrep()
{
    if (m_state != ExperimentState::Ready) return;

    // 硬件零点设置后不会失效，返回 Prep 仅切换控制模式，不清除零点状态。
    // m_zeroSet 保持上次设置的结果（由 hasEverSetZero 辅助 UI 决策）。

    // 清理移动状态 + 自动实验进度
    m_coordinator->resetMoveSession();
    resetAutoProgress();

    setState(ExperimentState::Prep);
}

// ==================== 运动命令 ====================

void ExperimentRunner::moveMotor(int motorIndex, double target_mm, quint16 speed)
{
    if (motorIndex < 0 || motorIndex >= m_motorPtrs.size()) return;
    m_motorPtrs[motorIndex]->moveToPosition(target_mm, speed);
}

void ExperimentRunner::syncMoveToPosition(double target_mm, quint16 speed)
{
    m_coordinator->syncMoveToPosition(target_mm, speed);
}

// ==================== 零点/清零 ====================

void ExperimentRunner::setMotorZero()
{
    m_coordinator->syncSetZero();
}

void ExperimentRunner::setLoadCellZero()
{
    if (m_loadCell) m_loadCell->setZero();
}

void ExperimentRunner::zeroDisplacementSensors()
{
    for (auto *d : m_dispPtrs) d->zero();
}

// ==================== 自动实验 ====================

void ExperimentRunner::startAutoExperiment()
{
    // 允许从 Ready 状态直接开始新实验（用户在 AUTO 标签页里重复点击是很常见的需求）
    if (m_state == ExperimentState::Ready) {
        if (!m_zeroSet) return;
        setState(ExperimentState::AutoTest);
    }

    if (m_state != ExperimentState::AutoTest) return;

    resetAutoProgress();
    m_coordinator->resetMoveSession();

    // 安全启动检查：如果当前位置不在0，必须先回零
    const double ZERO_TOLERANCE_MM = 0.05;
    double firstPos = m_lastMotorPositions.isEmpty() ? 0.0 : m_lastMotorPositions.first();
    if (std::abs(firstPos) > ZERO_TOLERANCE_MM) {
        m_preStartReturnToZeroPending = true;
        double speed = m_config->motorConfigs().first().defaultSpeed;
        m_coordinator->syncMoveToPosition(0.0, speed);
        m_autoSubState = AutoSubState::MovingToTarget;
        return;
    }

    advanceAutoSequence();
}

void ExperimentRunner::resetAutoProgress()
{
    m_autoRound = 0;
    m_autoStep = 0;
    m_loading = true;
    m_autoSubState = AutoSubState::Idle;
    m_currentTarget_mm = 0.0;
    m_preStartReturnToZeroPending = false;

    const auto &cfg = m_config->autoTestConfig();
    int totalSteps = static_cast<int>(cfg.endPosition_mm / cfg.stepInterval_mm);
    emit autoProgressUpdated(0, cfg.rounds, 0, totalSteps);
}

bool ExperimentRunner::isAutoExperimentRunning() const
{
    if (m_state != ExperimentState::AutoTest)
        return false;

    // 运行中的状态：正在移动或停留等待，或两阶段刚度会话进行中（不允许切出页面）
    return m_autoSubState == AutoSubState::MovingToTarget ||
           m_autoSubState == AutoSubState::DwellWaiting ||
           stiffnessSessionActive();
}

bool ExperimentRunner::motorsAtZeroPosition(double toleranceMm) const
{
    if (m_lastMotorPositions.isEmpty())
        return true; // 还没有位置数据，视为安全

    for (double pos : m_lastMotorPositions) {
        if (std::abs(pos) > toleranceMm)
            return false;
    }
    return true;
}

void ExperimentRunner::advanceAutoSequence()
{
    const auto &cfg = m_config->autoTestConfig();
    int totalSteps = static_cast<int>(cfg.endPosition_mm / cfg.stepInterval_mm);

    if (m_loading) {
        m_autoStep++;
        if (m_autoStep > totalSteps) {
            // 加载完成 → 转为卸载
            m_loading = false;
            m_autoStep = totalSteps - 1;
        }
    } else {
        m_autoStep--;
        if (m_autoStep < 0) {
            // 卸载完成 → 本轮结束
            m_autoRound++;
            emit autoProgressUpdated(m_autoRound, cfg.rounds, 0, totalSteps);
            if (m_autoRound >= cfg.rounds) {
                double speed = m_config->motorConfigs().first().defaultSpeed;
                m_coordinator->syncMoveToPosition(0.0, speed);
                resetAutoProgress();
                setState(ExperimentState::Ready);
                return;
            }
            m_loading = true;
            m_autoStep = 1;
        }
    }

    m_currentTarget_mm = m_autoStep * cfg.stepInterval_mm;
    double speed = m_config->motorConfigs().first().defaultSpeed;
    m_coordinator->syncMoveToPosition(m_currentTarget_mm, speed);
    m_autoSubState = AutoSubState::MovingToTarget;
    emit autoProgressUpdated(m_autoRound + 1, cfg.rounds, m_autoStep, totalSteps);
}

void ExperimentRunner::onMotorTargetReached()
{
    if (m_state != ExperimentState::AutoTest) return;

    // 特殊处理：启动前的安全回零已完成
    if (m_preStartReturnToZeroPending) {
        m_preStartReturnToZeroPending = false;
        m_autoSubState = AutoSubState::Idle;
        advanceAutoSequence();
        return;
    }

    // 到位后启动停留定时器
    int dwell = m_config->effectiveDwellTimeMs();
    m_dwellTimer.start(dwell);
    m_autoSubState = AutoSubState::DwellWaiting;
}

void ExperimentRunner::onDwellTimerTimeout()
{
    if (m_state != ExperimentState::AutoTest) return;



    // 停留结束 → 记录1组快照（带有效位与时间戳；无效样本不会被写成“好数据”而不加标记）
    DataPoint dp = makeRecordPoint();
    QMetaObject::invokeMethod(m_recorder, "recordSnapshot", Qt::QueuedConnection,
                              Q_ARG(DataPoint, dp));
    emit autoStepCompleted(m_currentTarget_mm);

    // 进入下一步
    advanceAutoSequence();
}

void ExperimentRunner::onLoadCellOverload(int channel, double rawValue)
{
    emit overloadAlarm(channel, rawValue);
}

// ==================== 停止/急停 ====================

void ExperimentRunner::stopExperiment()
{
    m_coordinator->syncStop();
    if (stiffnessSessionActive())
        requestSoftwareStop();
    m_dwellTimer.stop();
    m_coordinator->resetMoveSession();
    resetAutoProgress();
    setState(ExperimentState::Ready);
}

void ExperimentRunner::stopAllMotors()
{
    emergencyStopOnly();
}

void ExperimentRunner::stopAutoAndReturn()
{
    resetAutoProgress();
    m_coordinator->resetMoveSession();
    emergencyStop();
}

void ExperimentRunner::emergencyStopOnly()
{
    auto motorCfgs = m_config->motorConfigs();
    if (motorCfgs.size() >= 2)
        m_adapter->enqueueEmergencyStop(motorCfgs[0].slaveId, motorCfgs[1].slaveId);
    else if (motorCfgs.size() == 1)
        m_adapter->enqueueEmergencyStop(motorCfgs[0].slaveId, motorCfgs[0].slaveId);
    m_dwellTimer.stop();
}

void ExperimentRunner::goHome()
{
    double speed = m_config->motorConfigs().first().defaultSpeed;
    m_coordinator->syncMoveToPosition(0.0, speed);
}

void ExperimentRunner::emergencyStop()
{
    auto motorCfgs = m_config->motorConfigs();
    if (motorCfgs.size() >= 2) {
        m_adapter->enqueueEmergencyStop(motorCfgs[0].slaveId, motorCfgs[1].slaveId);
    } else if (motorCfgs.size() == 1) {
        m_adapter->enqueueEmergencyStop(motorCfgs[0].slaveId, motorCfgs[0].slaveId);
    }

    m_dwellTimer.stop();

    // 启动急停确认：由轮询 burst 持续读取电机状态，
    // 当所有电机状态变为 !running && !fault 时，触发 onEmergencyStopConfirmed()
    m_emergencyStopPending = true;
    m_emergencyMotorsConfirmed.clear();

    // 加一个兜底定时器：如果 2 秒内未确认，强制回零
    QTimer::singleShot(2000, this, [this]() {
        if (m_emergencyStopPending) {
            m_emergencyStopPending = false;
            m_emergencyMotorsConfirmed.clear();
            onEmergencyStopConfirmed();
        }
    });
}

void ExperimentRunner::onEmergencyStopConfirmed()
{
    m_coordinator->resetMoveSession();

    for (auto *motor : m_motorPtrs)
        motor->clearEmergency();

    double speed = m_config->motorConfigs().first().defaultSpeed;
    m_coordinator->syncMoveToPosition(0.0, speed);
    resetAutoProgress();
    setState(ExperimentState::Ready);
}

// ==================== 手动采集 ====================

void ExperimentRunner::manualCapture(const QVector<QPair<QString, QString>> &extraFields)
{
    if (!m_recorder->isRecording()) return;

    DataPoint dp = makeRecordPoint(extraFields);
    QMetaObject::invokeMethod(m_recorder, "recordSnapshot", Qt::QueuedConnection,
                              Q_ARG(DataPoint, dp));
}

// ==================== 新建实验文件 ====================

bool ExperimentRunner::newExperiment(const QString &description)
{
    return m_recorder->openNewFile("./result", description);
}


// ==================== 两阶段刚度加载（MotionClient / StiffnessFacade） ====================

namespace {
QString stiffnessPhaseName(motion::StiffnessPhase phase)
{
    switch (phase) {
    case motion::StiffnessPhase::Idle: return QStringLiteral("空闲");
    case motion::StiffnessPhase::ContactSeek: return QStringLiteral("寻找接触");
    case motion::StiffnessPhase::Balancing: return QStringLiteral("力平衡中");
    case motion::StiffnessPhase::BalanceQualified: return QStringLiteral("平衡已合格");
    case motion::StiffnessPhase::SynchronousLoading: return QStringLiteral("同步位移加载");
    case motion::StiffnessPhase::Stopping: return QStringLiteral("软件停止中");
    case motion::StiffnessPhase::Faulted: return QStringLiteral("故障锁存");
    }
    return QStringLiteral("未知");
}
}  // namespace

motion::TimeNs ExperimentRunner::monotonicNow() const
{
    return motion::TimeNs::from_ns(m_monoClock.isValid() ? m_monoClock.nsecsElapsed() : 0);
}

bool ExperimentRunner::stiffnessSessionActive() const
{
    const auto phase = m_motion.facadeStatus().phase;
    return phase != motion::StiffnessPhase::Idle
        && phase != motion::StiffnessPhase::Stopping
        && phase != motion::StiffnessPhase::Faulted;
}

motion::StiffnessFacadeStatus ExperimentRunner::stiffnessFacadeStatus() const
{
    return m_motion.facadeStatus();
}

stiffness::CoordinateStatus ExperimentRunner::stiffnessCoordinates() const
{
    return m_motion.coordinates();
}

const stiffness::SensorCache &ExperimentRunner::stiffnessSensors() const
{
    return m_motion.sensors();
}

void ExperimentRunner::ingestDisplacementSample(int idx, double valueMm, qint64 receiveTimeMs,
                                                quint64 seq, bool valid)
{
    if (idx != 0 && idx != 1)
        return;
    m_motion.noteDisplacement(idx, valueMm, receiveTimeMs, seq, valid, monotonicNow());
    refreshStiffnessQuality();
}

void ExperimentRunner::ingestForceSamples(double f1, double f2)
{
    const motion::TimeNs now = monotonicNow();
    const qint64 ms = now.ns / 1000000;
    ++m_forceSeq;
    m_motion.noteForce(0, f1, ms, m_forceSeq, now);
    m_motion.noteForce(1, f2, ms, m_forceSeq, now);
    refreshStiffnessQuality();
}

void ExperimentRunner::refreshStiffnessQuality()
{
    if (!m_motion.haveRequest())
        return;
    const auto phase = m_motion.facadeStatus().phase;
    if (phase == motion::StiffnessPhase::Idle
        || phase == motion::StiffnessPhase::Stopping
        || phase == motion::StiffnessPhase::Faulted)
        return;

    motion::MetresPerSecond vL{}, vR{};
    bool velOk = true;
    for (int side = 0; side < 2; ++side) {
        motion::DisplacementSample prev{};
        if (!m_motion.takePrevDisplacement(side, &prev)) {
            velOk = false;
            break;
        }
        motion::MetresPerSecond v{};
        if (!stiffness::StiffnessMotionBridge::differenceVelocity(prev, m_motion.sensors().disp[side], &v)) {
            velOk = false;
            break;
        }
        if (side == 0) vL = v;
        else vR = v;
    }

    const bool protectiveClear = !m_motion.service().protective().isRaised();
    const motion::Result r = m_motion.refreshQuality(monotonicNow(), vL, vR, velOk, protectiveClear);
    if (!r.isOk() && r.status != motion::Status::Rejected)
        emit errorOccurred(QString::fromUtf8(r.reason ? r.reason : "refreshQuality failed"));
    emit stiffnessStatusUpdated();
}

DataPoint ExperimentRunner::makeRecordPoint(const QVector<QPair<QString, QString>> &extraFields) const
{
    DataPoint dp;
    dp.time = QTime::currentTime();
    const auto &s = m_motion.sensors();
    dp.force1 = s.force[0].valid ? s.force[0].value.v : m_cachedForce1;
    dp.force2 = s.force[1].valid ? s.force[1].value.v : m_cachedForce2;
    dp.disp1 = s.disp[0].seq != 0 ? s.disp[0].value.mm() : m_cachedDispSensor1;
    dp.disp2 = s.disp[1].seq != 0 ? s.disp[1].value.mm() : m_cachedDispSensor2;
    dp.force1Valid = s.force[0].valid && s.force[0].quality != motion::SampleQuality::Invalid;
    dp.force2Valid = s.force[1].valid && s.force[1].quality != motion::SampleQuality::Invalid;
    dp.disp1Valid = s.disp[0].valid;
    dp.disp2Valid = s.disp[1].valid;
    dp.force1Seq = s.force[0].seq;
    dp.force2Seq = s.force[1].seq;
    dp.disp1Seq = s.disp[0].seq;
    dp.disp2Seq = s.disp[1].seq;
    dp.force1ReceiveTimeMs = s.force[0].receiveTime.ns / 1000000;
    dp.force2ReceiveTimeMs = s.force[1].receiveTime.ns / 1000000;
    dp.disp1ReceiveTimeMs = s.disp[0].receiveTime.ns / 1000000;
    dp.disp2ReceiveTimeMs = s.disp[1].receiveTime.ns / 1000000;
    const auto coord = m_motion.coordinates();
    dp.s_mm = coord.s.mm();
    dp.b_mm = coord.b.mm();
    dp.coordinatesValid = coord.valid && coord.fromApplicationAxes;
    dp.stiffnessPhase = stiffnessPhaseName(m_motion.facadeStatus().phase);
    dp.extraFields = extraFields;
    return dp;
}

bool ExperimentRunner::startForceBalance(const motion::StiffnessFacadeRequest &req)
{
    if (m_state == ExperimentState::Ready) {
        if (!m_zeroSet)
            return false;
        setState(ExperimentState::AutoTest);
    }
    if (m_state != ExperimentState::AutoTest)
        return false;

    const motion::Result r = m_motion.startBalance(req);
    if (!r.isOk()) {
        emit errorOccurred(QString::fromUtf8(r.reason ? r.reason : "startForceBalance failed"));
        emit stiffnessStatusUpdated();
        return false;
    }
    emit stiffnessStatusUpdated();
    return true;
}

bool ExperimentRunner::startSynchronousLoading()
{
    if (m_state != ExperimentState::AutoTest)
        return false;
    const motion::Result r = m_motion.startSynchronousLoading();
    if (!r.isOk()) {
        emit errorOccurred(QString::fromUtf8(r.reason ? r.reason : "startSynchronousLoading failed"));
        emit stiffnessStatusUpdated();
        return false;
    }
    emit stiffnessStatusUpdated();
    return true;
}

bool ExperimentRunner::requestSoftwareStop()
{
    const motion::Result r = m_motion.requestSoftwareStop(motion::StopPolicy::ControlledDecel);
    if (!r.isOk()) {
        emit errorOccurred(QString::fromUtf8(r.reason ? r.reason : "requestSoftwareStop failed"));
        emit stiffnessStatusUpdated();
        return false;
    }
    emit stiffnessStatusUpdated();
    return true;
}
