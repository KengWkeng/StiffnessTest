#ifdef BENCH_HAS_RUNTIME
#include "app/RuntimeClient.h"
#endif
#include "ExperimentRunner.h"
#include "ConfigManager.h"
#include "HardwareAccessPolicy.h"
#include "hal/ModbusRtuAdapter.h"
#include "devices/IMotor.h"
#include "devices/ModbusMotor.h"
#include "devices/ILoadCell.h"
#include "devices/ModbusLoadCell.h"
#include "devices/IDisplacementSensor.h"
#include "devices/ModbusDisplacementSensor.h"
#include "MotorCoordinator.h"
#include "DataRecorder.h"
#include <QThread>
#include <cmath>
#include <QStandardPaths>
#include <QUuid>
#include <QTimeZone>

ExperimentRunner::ExperimentRunner(ConfigManager *config, QObject *parent)
    : QObject(parent), m_config(config)
{
    m_coordinator = new MotorCoordinator(this);

    // DataRecorder 运行在独立线程（Thread 3），线程手动管理生命周期
    m_recorder = new DataRecorder();
    m_recorderThread = new QThread();  // 不绑定 parent，手动管理
    m_recorder->moveToThread(m_recorderThread);
    connect(m_recorderThread, &QThread::finished, m_recorder, &QObject::deleteLater);
    m_recorderThread->start();

    connect(&m_simulationTimer, &QTimer::timeout, this, &ExperimentRunner::advanceGuiSimulation);
    connect(m_recorder, &DataRecorder::simulationLogOpened, this, [this](bool ready) {
        m_simulationLogReady=ready;
        if(ready) logSimulation("显式离线模拟 TEST_SIMULATION 已连接；虚拟反馈独立且hardwareFeedbackValid=false；仅轴0单轴定位/停止，禁止双轴同步/力控/回零。");
        else { m_simulationTimer.stop(); m_offlineMotion.closePlayback(); emit errorOccurred("模拟后台日志不可写，已丢弃虚拟装配；拒绝输出，请显式重新连接"); }
    });
    connect(m_recorder, &DataRecorder::simulationEventWritten, this, &ExperimentRunner::simulationEvent);
    // 停留定时器
    connect(&m_dwellTimer, &QTimer::timeout, this, &ExperimentRunner::onDwellTimerTimeout);
    m_dwellTimer.setSingleShot(true);
}

ExperimentRunner::~ExperimentRunner()
{
    m_simulationTimer.stop();
    m_dwellTimer.stop();
    // 离线构建不会打开生产实验文件；不在析构中发停止设备命令或强杀线程。
    if (m_recorder && m_recorderThread) {
        QMetaObject::invokeMethod(m_recorder, [recorder = m_recorder] { recorder->closeFile(); },
                                  Qt::BlockingQueuedConnection);
        m_recorderThread->quit();
        m_recorderThread->wait();
        delete m_recorderThread;
        m_recorderThread = nullptr;
        m_recorder = nullptr;
    }
}

bool ExperimentRunner::initialize(ModbusRtuAdapter *adapter)
{
    if (rejectHardwareOperation()) return false;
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
            QString error;
            if (!cfg.ready(error)) continue;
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
            m_displacementSlots.insert(idx, disp);
            connect(disp, &ModbusDisplacementSensor::sampleChanged, this,
                    [this, idx](DisplacementSample sample) {
                        const double value = sample.valid ? sample.value_mm
                            : std::numeric_limits<double>::quiet_NaN();
                        if (idx == 0) m_cachedDispSensor1 = value;
                        else if (idx == 1) m_cachedDispSensor2 = value;
                        emit displacementUpdated(idx, value);
                    });
            connect(disp, &ModbusDisplacementSensor::acquisitionError,
                    this, &ExperimentRunner::errorOccurred);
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
    for (const auto &cfg : m_config->displacementSensorConfigs()) {
        QString error;
        if (cfg.ready(error)) m_slaveToNames[static_cast<quint8>(cfg.slaveId)].append(cfg.name);
    }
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
    for (const auto &cfg : m_config->displacementSensorConfigs()) {
        QString error;
        if (!cfg.ready(error)) continue;
        const auto command = ModbusDisplacementSensor::readCommand(static_cast<quint8>(cfg.slaveId));
        tasks.append({command.slaveId, command.startAddress, command.readCount});
    }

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
#ifdef BENCH_HAS_RUNTIME
    if(m_runtimeSelected){
        if(!m_runtimeActive || !m_runtimeClient || !m_runtimeClient->move(motorIndex,target_mm/1000.0))emit errorOccurred("独立FAKE运行时未就绪或不支持此轴；不回退旧后端");
        return;
    }
#endif
    Q_UNUSED(speed); // 旧UI速度参数不是规划限值来源；算法和v/a/j只取已校验配置。
    if (m_offlineMotion.playbackEnabled()) {
        if (!m_simulationLogReady) { emit errorOccurred("TEST_SIMULATION后台文件未就绪，拒绝输出"); return; }
        const auto r=m_offlineMotion.startPlayback(m_config->hardwareInventory(),motorIndex,target_mm);
        publishSimulation(r);
        logSimulation(QString("定位提交 axis=%1 targetMm=%2 status=%3 reason=%4").arg(motorIndex).arg(target_mm).arg(int(r.result.status)).arg(r.result.reason));
        if(m_offlineMotion.playbackBusy())m_simulationTimer.start(m_offlineMotion.playbackPeriodMs());
        return;
    }
    if (m_offlineMotion.isSimulation()) {
        publishSimulation(m_offlineMotion.submit(m_config->hardwareInventory(), {motorIndex}, target_mm));
        return;
    }
    rejectHardwareOperation();
}

void ExperimentRunner::syncMoveToPosition(double target_mm, quint16 speed)
{
    Q_UNUSED(speed);
    if(m_runtimeSelected){emit errorOccurred("独立运行时首版不支持双轴/自动实验");return;}
    if(m_offlineMotion.playbackEnabled()) { logSimulation("拒绝：双轴同步/回零未实现");emit errorOccurred("TEST_SIMULATION仅轴0单轴定位；双轴同步/回零未实现");return; }
    if (m_offlineMotion.isSimulation()) {
        publishSimulation(m_offlineMotion.submit(m_config->hardwareInventory(), {0, 1}, target_mm));
        return;
    }
    rejectHardwareOperation();
}

// ==================== 零点/清零 ====================

void ExperimentRunner::setMotorZero()
{
    if (rejectHardwareOperation()) return;
    m_coordinator->syncSetZero();
}

void ExperimentRunner::setLoadCellZero()
{
    if (rejectHardwareOperation()) return;
    if (m_loadCell) m_loadCell->setZero();
}

void ExperimentRunner::zeroDisplacementSensors()
{
    if (rejectHardwareOperation()) return;
    for (auto *d : m_dispPtrs) d->zero();
}

// ==================== 自动实验 ====================

void ExperimentRunner::startAutoExperiment()
{
    if (rejectHardwareOperation()) return;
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

    // 运行中的状态：正在移动或停留等待（不允许切出页面）
    return m_autoSubState == AutoSubState::MovingToTarget ||
           m_autoSubState == AutoSubState::DwellWaiting;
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



    // 停留结束 → 记录1组快照（从数据流缓存取当前最新值）
    DataPoint dp;
    dp.time = QTime::currentTime();
    dp.force1 = m_cachedForce1;
    dp.force2 = m_cachedForce2;
    dp.disp1 = latestDisplacementMm(0);
    dp.disp2 = latestDisplacementMm(1);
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
    if (m_runtimeSelected || m_offlineMotion.playbackEnabled() || m_offlineMotion.isSimulation()) { cancelSimulatedMove(); return; }
    if (rejectHardwareOperation()) return;
    m_coordinator->syncStop();
    m_dwellTimer.stop();
    m_coordinator->resetMoveSession();
    resetAutoProgress();
    setState(ExperimentState::Ready);
}

void ExperimentRunner::stopAllMotors()
{
#ifdef BENCH_HAS_RUNTIME
    if(m_runtimeSelected){if(m_runtimeClient)m_runtimeClient->stop();return;}
#endif
    if (m_runtimeSelected || m_offlineMotion.playbackEnabled() || m_offlineMotion.isSimulation()) { cancelSimulatedMove(); return; }
    if (rejectHardwareOperation()) return;
    emergencyStopOnly();
}

void ExperimentRunner::stopAutoAndReturn()
{
    if (m_runtimeSelected || m_offlineMotion.playbackEnabled() || m_offlineMotion.isSimulation()) { cancelSimulatedMove(); return; }
    if (rejectHardwareOperation()) return;
    resetAutoProgress();
    m_coordinator->resetMoveSession();
    emergencyStop();
}

void ExperimentRunner::emergencyStopOnly()
{
    if (m_runtimeSelected || m_offlineMotion.playbackEnabled() || m_offlineMotion.isSimulation()) { cancelSimulatedMove(); return; }
    if (rejectHardwareOperation()) return;
    auto motorCfgs = m_config->motorConfigs();
    if (motorCfgs.size() >= 2)
        m_adapter->enqueueEmergencyStop(motorCfgs[0].slaveId, motorCfgs[1].slaveId);
    else if (motorCfgs.size() == 1)
        m_adapter->enqueueEmergencyStop(motorCfgs[0].slaveId, motorCfgs[0].slaveId);
    m_dwellTimer.stop();
}

void ExperimentRunner::goHome()
{
    if (m_offlineMotion.isSimulation()) { syncMoveToPosition(0.0, 0); return; }
    if (rejectHardwareOperation()) return;
    double speed = m_config->motorConfigs().first().defaultSpeed;
    m_coordinator->syncMoveToPosition(0.0, speed);
}

void ExperimentRunner::emergencyStop()
{
    if (m_runtimeSelected || m_offlineMotion.playbackEnabled() || m_offlineMotion.isSimulation()) { cancelSimulatedMove(); return; }
    if (rejectHardwareOperation()) return;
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
    if (rejectHardwareOperation()) return;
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
    if (rejectHardwareOperation()) return;
    if (!m_recorder->isRecording()) return;

    DataPoint dp;
    dp.time = QTime::currentTime();
    dp.force1 = m_cachedForce1;
    dp.force2 = m_cachedForce2;
    dp.disp1 = latestDisplacementMm(0);
    dp.disp2 = latestDisplacementMm(1);
    dp.extraFields = extraFields;
    QMetaObject::invokeMethod(m_recorder, "recordSnapshot", Qt::QueuedConnection,
                              Q_ARG(DataPoint, dp));
}

// ==================== 新建实验文件 ====================

bool ExperimentRunner::newExperiment(const QString &description)
{
    if (rejectHardwareOperation()) return false;
    return m_recorder->openNewFile("./result", description);
}


bool ExperimentRunner::rejectHardwareOperation()
{
    if (HardwareAccessPolicy::enabled)
        return false;
    if(m_offlineMotion.playbackEnabled()) logSimulation("拒绝：本基本版未支持自动实验/力控/硬件置零和真实设备操作");
    emit errorOccurred("当前仅支持离线软件验证：IgH执行/周期反馈尚未接入，不使用旧串口兜底，不发送设备命令。");
    return true;
}

motion::PlanResult ExperimentRunner::prepareConfiguredMove(int axisIndex, double startMm, double targetMm) const
{
    const auto inventory = m_config->hardwareInventory();
    const auto axes = inventory.document.value("axes").toArray();
    if (m_config->isEthercatProfile() && axisIndex >= 0 && axisIndex < axes.size())
        return ConfiguredMotionPlanning::prepareMillimetres(inventory,
            axes[axisIndex].toObject().value("id").toString(), startMm, targetMm);
    motion::PlanResult result;
    result.result = motion::Result::err(motion::Status::InvalidArgument, "Configured application axis missing");
    return result;
}


void ExperimentRunner::selectOfflineMotionMode(OfflineMotionMode mode)
{
    const auto cancelled = m_offlineMotion.cancel();
    if (cancelled.commandId.value) publishSimulation(cancelled);
    m_offlineMotion.selectMode(mode);
    emit errorOccurred(mode == OfflineMotionMode::ExplicitSimulation
        ? "TEST_SIMULATION：已显式选择软件模拟；起点必须另行提供，不代表反馈、标定或运动许可。"
        : "模拟模式已关闭；真实硬件连接和运动仍禁止。");
}

bool ExperimentRunner::setSimulationStartPositions(const QMap<int, double> &startsMm)
{
    return m_offlineMotion.setStarts(m_config->hardwareInventory(), startsMm);
}

void ExperimentRunner::publishSimulation(const OfflineMotionResult &result)
{
    m_lastSimulation = result;
    emit simulationCommandResult(result);
    if (!result.result.isOk())
        emit errorOccurred(QStringLiteral("TEST_SIMULATION拒绝：") + QString::fromUtf8(result.result.reason ? result.result.reason : "Unknown simulation failure"));
}

OfflineMotionResult ExperimentRunner::completeSimulatedMove()
{
    publishSimulation(m_offlineMotion.completeSimulation(m_config->hardwareInventory()));
    return m_lastSimulation;
}

OfflineMotionResult ExperimentRunner::cancelSimulatedMove()
{
#ifdef BENCH_HAS_RUNTIME
    if(m_runtimeSelected){if(m_runtimeClient)m_runtimeClient->stop();return m_lastSimulation;}
#endif
    if(m_offlineMotion.playbackEnabled()) {
        publishSimulation(m_offlineMotion.stopPlayback());
        logSimulation("停止请求：只冻结虚拟参考；Stopping不代表实测停稳，保留票据至逻辑期限收尾。");
    } else publishSimulation(m_offlineMotion.cancel());
    return m_lastSimulation;
}

motion::Result ExperimentRunner::rotateSimulationSession()
{
    return m_offlineMotion.rotateSimulationSession();
}


bool ExperimentRunner::activateGuiSimulation() {
#ifdef BENCH_HAS_RUNTIME
    if(m_runtimeSelected){
        if(!m_runtimeClient||!m_runtimeClient->ready()){emit errorOccurred("独立FAKE服务未完成握手；不回退GUI虚拟拍");return false;}
        m_runtimeActive=true;
        emit simulationEvent("已连接独立FAKE服务；GUI不驱动周期，hardwareFeedbackValid=false");return true;
    }
#endif
    QString error;
    if(!m_config->isEthercatProfile() || !m_offlineMotion.openPlayback(m_config->hardwareInventory(),error)) {
        emit errorOccurred("离线模拟未启用："+error); return false;
    }
    m_simulationLogReady=false;
    m_simulationLogPath=QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+"/simulation-"+QUuid::createUuid().toString(QUuid::WithoutBraces)+".log";
    QMetaObject::invokeMethod(m_recorder,[r=m_recorder,path=m_simulationLogPath]{r->openSimulationLog(path);},Qt::QueuedConnection);
    return true;
}
void ExperimentRunner::deactivateGuiSimulation() {
#ifdef BENCH_HAS_RUNTIME
    if(m_runtimeSelected&&m_runtimeClient){m_runtimeActive=false;m_runtimeClient->stop();}
#endif
    m_simulationTimer.stop();m_offlineMotion.closePlayback();m_simulationLogReady=false;
    // 关闭仅丢弃软件虚拟装配；既不发设备停机命令，也不声称运行中的硬件已停。
}
void ExperimentRunner::logSimulation(const QString &text) {
    const auto line=QDateTime::currentDateTimeUtc().toTimeZone(QTimeZone("Asia/Shanghai")).toString(Qt::ISODateWithMs)+" [Asia/Shanghai] TEST_SIMULATION "+text;
    QMetaObject::invokeMethod(m_recorder,[r=m_recorder,line]{r->appendSimulationEvent(line);},Qt::QueuedConnection);
}
void ExperimentRunner::advanceGuiSimulation() {
    const auto r=m_offlineMotion.tickPlayback(m_config->hardwareInventory());
    m_lastSimulation=r;emit simulationCommandResult(r);
    QString phase;
    switch(r.state) {
    case motion::CommandState::Received: phase="等待准入";break;
    case motion::CommandState::Accepted: phase="已接受";break;
    case motion::CommandState::Active: phase="逐拍输出参考";break;
    case motion::CommandState::Stopping: phase="参考已冻结，等待逻辑期限收尾（非实测停稳）";break;
    case motion::CommandState::Completed: phase="参考轨迹完成（非实测到位）";break;
    case motion::CommandState::Cancelled: phase="已取消（未实测）";break;
    default: phase="拒绝/故障终态（未实测）";break;
    }
    const QString state=phase+QString(" state=%1 status=%2 %3；hardwareFeedbackValid=false，非实测到位").arg(int(r.state)).arg(int(r.result.status)).arg(r.result.reason ? r.result.reason : "");
    emit simulationReferenceUpdated(0,m_offlineMotion.playbackPositionMm(),state);
    logSimulation(QString("ticket=%1 commandMm=%2 %3").arg(r.commandId.value).arg(m_offlineMotion.playbackPositionMm(),0,'g',15).arg(state));
    if(!m_offlineMotion.playbackBusy()) {
        m_simulationTimer.stop();
        logSimulation(r.state==motion::CommandState::Completed ? "参考轨迹逐拍输出完成（数学完成，非实测到位）" : "虚拟票据已终态；停止/错误不代表实机停稳");
    }
}


bool ExperimentRunner::guiSimulationEnabled() const {
#ifdef BENCH_HAS_RUNTIME
    if (m_runtimeSelected)
        return m_runtimeActive && m_runtimeClient && m_runtimeClient->ready();
#endif
    return m_offlineMotion.playbackEnabled();
}

bool ExperimentRunner::guiSimulationBusy() const {
#ifdef BENCH_HAS_RUNTIME
    if (m_runtimeSelected)
        return m_runtimeClient && m_runtimeClient->busy();
#endif
    return m_offlineMotion.playbackBusy();
}

bool ExperimentRunner::connectRuntime(const QString &socketPath) {
#ifdef BENCH_HAS_RUNTIME
    if (guiSimulationBusy())
        return false;
    m_runtimeSelected = true;
    m_runtimeActive = false;
    m_simulationTimer.stop();
    m_offlineMotion.closePlayback();
    m_simulationLogPath = socketPath + ".csv";
    if (!m_runtimeClient) {
        m_runtimeClient = new RuntimeClient(this);
        connect(m_runtimeClient, &RuntimeClient::message, this,
                [this](const QString &text) { emit simulationEvent(text); });
        connect(m_runtimeClient, &RuntimeClient::statusChanged, this,
                [this](double q, double, int state, int reason) {
            emit simulationReferenceUpdated(0, q * 1000.0,
                QString("独立FAKE服务 state=%1 reason=%2；hardwareFeedbackValid=false")
                    .arg(state).arg(reason));
        });
    }
    return m_runtimeClient->open(socketPath);
#else
    Q_UNUSED(socketPath);
    return false;
#endif
}

// 记录时再次检查单调时钟年龄，避免事件循环未调度失效回调时记录旧值。
// 旧Modbus设备仍在非RT owner内；不阻塞查询其他线程，更不由RT读取QObject。
double ExperimentRunner::latestDisplacementMm(int index) const {
    const auto sensor = m_displacementSlots.value(index);
    if (!sensor || sensor->thread() != QThread::currentThread())
        return std::numeric_limits<double>::quiet_NaN();
    const auto sample = sensor->snapshot();
    return sample.valid ? sample.value_mm : std::numeric_limits<double>::quiet_NaN();
}
