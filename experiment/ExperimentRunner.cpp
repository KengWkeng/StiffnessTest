#include "ExperimentRunner.h"
#include "ConfigManager.h"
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
#include <QDebug>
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
    for (const auto &cfg : m_config->motorConfigs()) {
        auto *motor = new ModbusMotor(cfg, adapter);
        motor->initialize();  // 发送初始化命令（方向/速度/限位停车）
        m_motorPtrs.append(motor);
    }
    m_coordinator->setMotors(m_motorPtrs);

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
    for (const auto &cfg : m_config->displacementSensorConfigs()) {
        auto *disp = new ModbusDisplacementSensor(cfg, adapter);
        m_dispPtrs.append(disp);
        int idx = m_dispPtrs.size() - 1;
        connect(disp, &IDisplacementSensor::displacementRead, this,
                [this, idx](qint32 v) {
                    if (idx == 0)      m_cachedDispSensor1 = v;
                    else if (idx == 1) m_cachedDispSensor2 = v;
                    emit displacementUpdated(idx, v);
                });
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
                    if (i == 0) m_lastMotorPos_mm = p;   // 以1号电机位置作为自动实验参考位置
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
        emit zeroSetComplete();
    });
    connect(m_coordinator, &MotorCoordinator::syncFault, this, [this]() {
        emit errorOccurred("电机同步故障");
    });

    // 构建轮询列表并启动
    buildPollingList();
    startPolling();
    setState(ExperimentState::Prep);
    return true;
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
        tasks.append({static_cast<quint8>(cfg.slaveId), 0x0000, 2});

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
    m_zeroSet = false;

    // 返回准备模式时也要清理移动状态 + 自动实验进度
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

void ExperimentRunner::stopMotor(int motorIndex)
{
    if (motorIndex < 0 || motorIndex >= m_motorPtrs.size()) return;
    m_motorPtrs[motorIndex]->stop();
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
    // 允许从 Ready 状态直接开始新实验（用户在 AUTO 标签页里重复点击“开始”是很常见的需求）
    // 以前严格要求必须已经是 AutoTest，导致实验结束后或打断后点按钮完全没反应
    if (m_state == ExperimentState::Ready) {
        if (!m_zeroSet) {
            qDebug() << "[ExpRunner] startAutoExperiment blocked: zero not set";
            return;
        }
        qDebug() << "[ExpRunner] 从 Ready 自动进入 AutoTest 模式，准备开始新实验";
        setState(ExperimentState::AutoTest);
    }

    if (m_state != ExperimentState::AutoTest) {
        qDebug() << "[ExpRunner] startAutoExperiment blocked: state=" << static_cast<int>(m_state);
        return;
    }

    qDebug() << "[ExpRunner] startAutoExperiment called, lastPos=" << m_lastMotorPos_mm << "mm";

    // 1. 彻底重置自动实验内部状态 + 通知UI清空右边进度显示
    resetAutoProgress();

    // 2. 废弃任何残留的旧move会话（版本隔离）
    m_coordinator->resetMoveSession();

    // 3. 安全启动检查：如果当前位置不在0点，必须先回零
    const double ZERO_TOLERANCE_MM = 0.05;
    if (std::abs(m_lastMotorPos_mm) > ZERO_TOLERANCE_MM) {
        qDebug() << "[ExpRunner] 启动位置非0 ( " << m_lastMotorPos_mm << "mm )，先执行安全回零...";
        m_preStartReturnToZeroPending = true;

        double speed = m_config->motorConfigs().first().defaultSpeed;
        m_coordinator->syncMoveToPosition(0.0, speed);
        m_autoSubState = AutoSubState::MovingToTarget;  // 临时借用，表示正在为启动做准备
        return;   // 等待这个回零的 bothTargetReached 到达后再真正开始实验
    }

    // 4. 已经在0附近，直接开始正式实验序列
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

    // 通知UI立即清空进度显示
    const auto &cfg = m_config->autoTestConfig();
    int totalSteps = static_cast<int>(cfg.endPosition_mm / cfg.stepInterval_mm);
    emit autoProgressUpdated(0, cfg.rounds, 0, totalSteps);

    qDebug() << "[ExpRunner] resetAutoProgress -> UI进度已清零";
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
                // 全部轮次完成 → 回零点
                double speed = m_config->motorConfigs().first().defaultSpeed;
                qDebug() << "[ExpRunner] experiment complete, commanding final return to 0";
                m_coordinator->syncMoveToPosition(0.0, speed);
                resetAutoProgress();   // 让UI立刻显示“未开始”，即使回零move还在路上
                setState(ExperimentState::Ready);
                return;
            }
            m_loading = true;
            m_autoStep = 1;
        }
    }

    m_currentTarget_mm = m_autoStep * cfg.stepInterval_mm;
    double speed = m_config->motorConfigs().first().defaultSpeed;
    qDebug() << "[ExpRunner] advanceAutoSequence -> moving to" << m_currentTarget_mm << "mm, round" << (m_autoRound+1);
    m_coordinator->syncMoveToPosition(m_currentTarget_mm, speed);
    m_autoSubState = AutoSubState::MovingToTarget;
    emit autoProgressUpdated(m_autoRound + 1, cfg.rounds, m_autoStep, totalSteps);
}

void ExperimentRunner::onMotorTargetReached()
{
    if (m_state != ExperimentState::AutoTest) return;

    // 特殊处理：启动前的安全回零已完成 → 现在可以真正开始正式实验了
    if (m_preStartReturnToZeroPending) {
        m_preStartReturnToZeroPending = false;
        qDebug() << "[ExpRunner] 启动前安全回零完成，现在开始正式自动实验序列";
        m_autoSubState = AutoSubState::Idle;
        advanceAutoSequence();
        return;
    }

    qDebug() << "[ExpRunner] onMotorTargetReached (from coordinator), starting dwell" << m_config->effectiveDwellTimeMs() << "ms";

    // 到位后启动停留定时器
    int dwell = m_config->effectiveDwellTimeMs();
    m_dwellTimer.start(dwell);
    m_autoSubState = AutoSubState::DwellWaiting;
}

void ExperimentRunner::onDwellTimerTimeout()
{
    if (m_state != ExperimentState::AutoTest) return;

    qDebug() << "[ExpRunner] dwell timeout, target was" << m_currentTarget_mm << "mm, recording + advance";

    // 停留结束 → 记录1组快照（从数据流缓存取当前最新值）
    DataPoint dp;
    dp.time = QTime::currentTime();
    dp.force1 = m_cachedForce1;
    dp.force2 = m_cachedForce2;
    dp.disp1 = m_cachedDispSensor1;
    dp.disp2 = m_cachedDispSensor2;
    QMetaObject::invokeMethod(m_recorder, "recordSnapshot", Qt::QueuedConnection,
                              Q_ARG(DataPoint, dp));
    emit autoStepCompleted(m_currentTarget_mm);

    // 进入下一步
    advanceAutoSequence();
}

void ExperimentRunner::onLoadCellOverload(int channel, double rawValue)
{
    emit overloadAlarm(channel, rawValue);
    emergencyStop();  // 过载 → 急停+回零
}

// ==================== 停止/急停 ====================

void ExperimentRunner::stopExperiment()
{
    qDebug() << "[ExpRunner] stopExperiment called";
    m_coordinator->syncStop();
    m_dwellTimer.stop();

    // 打断实验时主动废弃当前同步移动 + 重置自动实验进度（关键！让UI和内部状态干净）
    m_coordinator->resetMoveSession();
    resetAutoProgress();

    setState(ExperimentState::Ready);
}

void ExperimentRunner::stopAllMotors()
{
    for (auto *motor : m_motorPtrs)
        motor->stop();
}

void ExperimentRunner::stopAutoAndReturn()
{
    qDebug() << "[ExpRunner] stopAutoAndReturn (emergency path)";

    // 立即重置UI和内部自动状态（右边进度会立刻变回“未开始”）
    resetAutoProgress();

    // 废弃当前 move 会话
    m_coordinator->resetMoveSession();

    emergencyStop();  // P0急停 + 轮询确认停止 + 回零 + setState(Ready)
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
    qDebug() << "[ExpRunner] onEmergencyStopConfirmed -> return to zero";

    // 废弃残留move
    m_coordinator->resetMoveSession();

    // 急停已确认 → 先清除急停位 → 再回零
    for (auto *motor : m_motorPtrs)
        motor->clearEmergency();
    double speed = m_config->motorConfigs().first().defaultSpeed;
    m_coordinator->syncMoveToPosition(0.0, speed);

    // 回零完成后也确保自动实验状态干净（UI进度清零）
    resetAutoProgress();

    setState(ExperimentState::Ready);
}

// ==================== 手动采集 ====================

void ExperimentRunner::manualCapture(const QVector<QPair<QString, QString>> &extraFields)
{
    if (!m_recorder->isRecording()) return;

    DataPoint dp;
    dp.time = QTime::currentTime();
    dp.force1 = m_cachedForce1;
    dp.force2 = m_cachedForce2;
    dp.disp1 = m_cachedDispSensor1;
    dp.disp2 = m_cachedDispSensor2;
    dp.extraFields = extraFields;
    QMetaObject::invokeMethod(m_recorder, "recordSnapshot", Qt::QueuedConnection,
                              Q_ARG(DataPoint, dp));
}

// ==================== 新建实验文件 ====================

bool ExperimentRunner::newExperiment(const QString &description)
{
    return m_recorder->openNewFile("./result", description);
}
