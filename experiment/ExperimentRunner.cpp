#include "ExperimentRunner.h"
#include "ConfigManager.h"
#include "hal/ModbusRtuAdapter.h"
#include "devices/IMotor.h"
#include "devices/ILoadCell.h"
#include "devices/IDisplacementSensor.h"
#include "devices/ModbusDisplacementSensor.h"
#include "MotorCoordinator.h"
#include "DataRecorder.h"
#include "ethercat/EthercatCycle.h"
#include "devices/EthercatAxis.h"
#include "devices/EthercatLinearAxis.h"
#include "ethercat/cycle_core.h"
#include "ethercat/cia402.h"
#include "ethercat/axis_units.h"
#include "ethercat/app_config.h"
#include "devices/EthercatLoadCell.h"
#include "ethercat/session_log.h"
#include "ethercat/igh_session.h"
#include <QMetaObject>
#include <QThread>
#include <cmath>
#include <algorithm>

namespace {

double configuredSpeed(ConfigManager *cfg, int axis = 0)
{
    if (!cfg) return 0;
    return cfg->axisCommandSpeed(axis);
}

}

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
    if (m_cycle) {
        m_cycle->requestStop();
        m_cycle->stopJoin(); /* 析构路径允许同步等待释放，避免线程还在跑时销毁对象 */
    }
    m_busStopping = false;
    m_busConnected = false;
    m_busConnecting = false;
    stopDispBuses();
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

bool ExperimentRunner::connectBus(ModbusRtuAdapter *adapter)
{
    m_adapter = adapter;
    if (m_busStopping) {
        m_initError = "正在断开或清理，完成前不能新建连接";
        return false;
    }
    if (m_busConnecting || m_busConnected) {
        m_initError = m_busConnected ? "总线已连接，请先断开" : "正在连接，请稍候";
        return false;
    }
    if (!m_config->isEthercatProfile()) {
        m_initError = "请先加载 EtherCAT 配置（config/config.ethercat.*.json）";
        emit errorOccurred(m_initError);
        return false;
    }
    m_ethercatProfile = true;
    m_initError.clear();
    const AppJson& app = m_config->appJson();
    bool need_ecat = app.io.enabled;
    for (const auto& ax : app.axes) if (ax.enabled) need_ecat = true;
    if (!need_ecat && app.buses.isEmpty()) {
        m_initError = "配置中没有启用的 EtherCAT 或位移设备";
        emit errorOccurred(m_initError);
        return false;
    }

    if (!app.log_dir.isEmpty() && !session_log_started()) {
        QByteArray logdir = app.log_dir.toUtf8();
        session_log_start(logdir.constData(), qPrintable(m_config->loadedPath()), "stiffness-ethercat-first");
    } else if (session_log_started()) {
        session_log_line(LOG_INFO, "session", "-", qPrintable(QString("使用配置 %1").arg(m_config->loadedPath())));
    } else {
        QByteArray logdir = app.log_dir.toUtf8();
        session_log_start(logdir.isEmpty() ? nullptr : logdir.constData(),
                          qPrintable(m_config->loadedPath()), "stiffness-ethercat-first");
    }

    if (m_busStopping || (m_cycle && m_cycle->isRunning())) {
        m_initError = "上一会话尚未释放完毕，请稍候再连接";
        emit errorOccurred(m_initError);
        return false;
    }
    teardownBusObjects();
    setState(ExperimentState::Init);
    m_busConnecting = true;
    m_busStopping = false;

    if (need_ecat) {
        if (!m_cycle) m_cycle = new EthercatCycle(this);
        if (m_cycle->threadJoinable() && !m_cycle->isRunning())
            m_cycle->stopJoin();
        disconnect(m_cycle, nullptr, this, nullptr);
        connect(m_cycle, &EthercatCycle::snapshotTick, this, &ExperimentRunner::onCycleSnapshotTick);
        connect(m_cycle, &EthercatCycle::logLine, this, &ExperimentRunner::onCycleLogLine);
        connect(m_cycle, &EthercatCycle::phaseChanged, this, &ExperimentRunner::onBusPhaseChanged);
        connect(m_cycle, &EthercatCycle::commandResult, this, &ExperimentRunner::onCycleCommandResult);
        if (!m_cycle->start(app)) {
            m_busConnecting = false;
            m_initError = "周期线程已在运行或无法启动";
            setState(ExperimentState::Error);
            emit busFailed(m_initError);
            return false;
        }
        /* 非阻塞：等待 onBusPhaseChanged，不在 GUI 线程 join。 */
    } else {
        startDispBuses();
        m_busConnecting = false;
        m_busConnected = true;
        setState(ExperimentState::Prep);
        emit busReady();
    }

    /* 位移总线：与 EtherCAT 并行，失败不阻断主站连接。 */
    for (const auto& bus : app.buses) {
        if (!bus.enabled) continue;
        /* 保留原位移线程创建逻辑：下面在 wire 时处理。此处仅标记。 */
        Q_UNUSED(bus);
    }
    return true;
}

void ExperimentRunner::onBusPhaseChanged(int phase)
{
    if (phase == IGH_PHASE_OPERATIONAL) {
        if (m_busStopping) {
            session_log_line(LOG_INFO, "session", "-", "已进入 OP，但已请求取消/断开，等待释放");
            return;
        }
        if (m_busConnected) return;
        const AppJson& app = m_config->appJson();
        int idx = 0;
        for (const auto& ax : app.axes) {
            if (idx >= 2) break;
            if (ax.enabled) {
                auto* motor = new EthercatAxis(idx, ax, m_cycle, this);
                m_ecatAxes.push_back(motor);
                m_motorPtrs.append(motor);
            }
            ++idx;
        }
        if (app.has_linear) {
            m_linearAxis = new EthercatLinearAxis(app.linear, m_cycle, this);
        }
                if (app.io.enabled) {
            m_ecatLoad = new EthercatLoadCell(m_cycle, this);
            m_loadCell = m_ecatLoad;
        }
        /* 位移 */
        int disp_idx = 0;
        for (const auto& bus : app.buses) {
            if (!bus.enabled) continue;
            for (const auto& s : bus.sensors) {
                if (!s.enabled) continue;
                /* 位移设备在原 initialize 中创建；这里调用已有路径会重复。
                   为最小改动：若尚未创建则在 connect 成功后再建。 */
                Q_UNUSED(s);
                Q_UNUSED(disp_idx);
            }
        }
        m_coordinator->setMotors(m_motorPtrs);
        startDispBuses();
        wireDeviceSignals();
        m_lastMotorPositions.resize(m_motorPtrs.size());
        m_zeroSet = false;
        for (const auto& ax : app.axes) {
            if (ax.enabled && ax.zero_counts) {
                m_zeroSet = true;
                m_hasEverSetZero = true;
            }
        }
        m_pendingZeroPersist = false;
        m_busConnecting = false;
        m_busConnected = true;
        session_log_line(LOG_INFO, "session", "-", m_cycle && m_cycle->simMode() ? "模拟域已运行（不是现场硬件）" : "硬件周期已进入 OP");
        setState(ExperimentState::Prep);
        emit busReady();
        return;
    }
    if (phase == IGH_PHASE_FAILED) {
        QString why = m_cycle ? m_cycle->lastError() : QString("EtherCAT 连接失败");
        if (why.isEmpty()) why = "EtherCAT 连接失败";
        const bool user_stop = m_busStopping;
        finishBusCleanup(!user_stop, user_stop ? QString("已取消连接") : why);
        return;
    }
    if (phase == IGH_PHASE_STOPPED) {
        finishBusCleanup(false, m_busStopping ? QString("已断开连接") : QString("总线已停止"));
    }
}

void ExperimentRunner::onCycleSnapshotTick()
{
    if (!m_cycle) return;
    BusSnapshot s;
    if (!m_cycle->latest(s)) return;
    trySubmitPendingEnable();
    for (auto* ax : m_ecatAxes) ax->applySnap(s);
    if (m_linearAxis) m_linearAxis->applySnap(s);
    if (m_ecatLoad) m_ecatLoad->applySnap(s);
    if (m_pendingZeroPersist && !m_ecatAxes.isEmpty()) {
        bool all = true;
        int32_t zeros[2] = {0, 0};
        for (auto* ax : m_ecatAxes) {
            if (!ax) continue;
            int i = ax->index();
            if (i < 0 || i > 1) { all = false; break; }
            if (!s.have_zero[i] || s.zero_seq[i] <= m_zeroSeqAtRequest[i])
                all = false;
            zeros[i] = s.zero[i];
        }
        if (all) {
            m_pendingZeroPersist = false;
            m_zeroSet = true;
            m_hasEverSetZero = true;
            QString err;
            if (!m_config->persistZeroCounts(zeros, &err))
                emit errorOccurred(QString("零点已锁存，但写回配置失败：%1").arg(err));
            emit zeroSetComplete();
        }
    }
    if (m_pendingLinearZeroPersist && m_linearAxis) {
        if (s.linear.have_zero && s.linear.zero_seq > m_linearZeroSeqAtRequest) {
            m_pendingLinearZeroPersist = false;
            QString err;
            if (!m_config->persistLinearZeroCounts(s.linear.zero, &err))
                emit errorOccurred(QString("直线步进零点已锁存，但写回配置失败：%1").arg(err));
        }
    }
    pollEstopHome();
}

void ExperimentRunner::onCycleLogLine(const QString &text)
{
    qInfo().noquote() << text;
    session_log_line(LOG_INFO, "cycle", "-", qPrintable(text));
}

uint8_t ExperimentRunner::connectedAxisMask() const
{
    uint8_t m = 0;
    for (auto* ax : m_ecatAxes) {
        if (ax) m = (uint8_t)(m | (1u << ax->index()));
    }
    return m;
}

uint8_t ExperimentRunner::systemEnableMask() const
{
    uint8_t m = connectedAxisMask();
    if (m_linearAxis && m_config) {
        const auto& L = m_config->appJson().linear;
        if (L.enabled && L.include_in_system_enable)
            m = (uint8_t)(m | LINEAR_AXIS_BIT);
    }
    return m;
}

uint8_t ExperimentRunner::systemQuickStopMask() const
{
    uint8_t m = connectedAxisMask();
    if (m_linearAxis && m_config) {
        const auto& L = m_config->appJson().linear;
        if (L.enabled && L.include_in_system_quick_stop)
            m = (uint8_t)(m | LINEAR_AXIS_BIT);
    }
    return m;
}


void ExperimentRunner::cancelConnect()
{
    if (!m_busConnecting || m_busStopping) return;
    requestBusStop("用户取消连接");
}

void ExperimentRunner::requestBusStop(const char *why)
{
    if (m_busStopping) {
        session_log_line(LOG_INFO, "session", "-", "requestBusStop 幂等忽略（已在清理）");
        return;
    }
    m_busStopping = true;
    session_log_line(LOG_INFO, "session", "-", why ? why : "requestBusStop");
    if (m_cycle) {
        m_cycle->requestStop();
        /* isRunning() 在 requestStop 后立即为 false，不得据此在 GUI 线程 join。
           等周期线程置 STOPPED/FAILED，由 onBusPhaseChanged -> finishBusCleanup。 */
        if (!m_cycle->threadJoinable()) {
            finishBusCleanup(false, QString::fromUtf8(why ? why : "已停止"));
        } else {
            const int gen = ++m_cleanupGen;
            QTimer::singleShot(15000, this, [this, gen]() {
                if (gen != m_cleanupGen || !m_busStopping) return;
                session_log_line(LOG_WARN, "session", "-", "清理超过 15s，强制 join 释放主站");
                finishBusCleanup(false, QString("清理超时，已强制释放"));
            });
        }
    } else {
        finishBusCleanup(false, QString::fromUtf8(why ? why : "已停止"));
    }
}

void ExperimentRunner::finishBusCleanup(bool failed, const QString &why)
{
    ++m_cleanupGen;
    abortEstopHome(QStringLiteral("连接已断开，回原点已中止"), false);
    clearManualMoveBusy(QStringLiteral("总线断开"));
    session_log_line(failed ? LOG_ERROR : LOG_INFO, "session", "-",
                     qPrintable(QString("finishBusCleanup begin failed=%1 %2").arg(int(failed)).arg(why)));
    if (m_cycle && m_cycle->threadJoinable()) {
        /* 线程在置 phase 后即将退出，join 应很快，不会做 activate。 */
        m_cycle->stopJoin();
    }
    stopDispBuses();
    for (auto *d : m_dispPtrs) { d->disconnect(); d->deleteLater(); }
    m_dispPtrs.clear();
    teardownBusObjects();
    m_busConnected = false;
    m_busConnecting = false;
    const bool was_stopping = m_busStopping;
    m_busStopping = false;
    m_zeroSet = false;
    if (failed && !was_stopping) {
        m_initError = why;
        setState(ExperimentState::Error);
        session_log_line(LOG_ERROR, "session", "-", qPrintable(why));
        emit busFailed(why);
        emit errorOccurred(why);
    } else {
        if (m_state != ExperimentState::Idle)
            setState(ExperimentState::Idle);
        session_log_line(LOG_INFO, "session", "-", "总线已断开（主站已释放）");
        emit busDisconnected();
    }
    session_log_line(LOG_INFO, "session", "-", "finishBusCleanup done / join done");
}

void ExperimentRunner::disconnectBus()
{
    if (m_busStopping) return;
    if (!m_busConnected && !m_busConnecting) {
        if (m_cycle && m_cycle->threadJoinable())
            finishBusCleanup(false, "回收残留会话");
        return;
    }
    requestBusStop(m_busConnecting ? "用户取消连接" : "用户断开连接");
}

void ExperimentRunner::teardownBusObjects()
{
    if (m_pendingEnable.mask && !m_pendingEnable.submitted) {
        clearPendingEnable(QStringLiteral("使能未执行：在 CSP 模式确认完成前已断开或取消连接"));
    } else if (m_pendingEnable.mask && m_pendingEnable.submitted) {
        clearPendingEnable(QStringLiteral("使能已下发，但在状态确认完成前连接已断开"));
    } else {
        clearPendingEnable();
    }
    if (m_coordinator) m_coordinator->setMotors({});
    /* 不 delete m_cycle：由 runner 持有，stopJoin 后可再次 start */
    for (auto* ax : m_ecatAxes) {
        ax->disconnect();
        ax->deleteLater();
    }
    m_ecatAxes.clear();
    m_motorPtrs.clear();
    if (m_linearAxis) {
        m_linearAxis->disconnect();
        m_linearAxis->deleteLater();
        m_linearAxis = nullptr;
    }
    m_pendingLinearZeroPersist = false;
    if (m_ecatLoad) {
        m_ecatLoad->disconnect();
        m_ecatLoad->deleteLater();
        m_ecatLoad = nullptr;
        m_loadCell = nullptr;
    }
    m_signalsWired = false;
}

void ExperimentRunner::wireDeviceSignals()
{
    if (m_signalsWired) return;
    m_signalsWired = true;
    for (int i = 0; i < m_motorPtrs.size(); ++i) {
        auto* motor = m_motorPtrs[i];
        connect(motor, &IMotor::positionChanged, this, [this, i](double p) {
            if (m_lastMotorPositions.size() <= i) m_lastMotorPositions.resize(i + 1);
            m_lastMotorPositions[i] = p;
            emit motorPositionUpdated(i, p);
        });
        connect(motor, &IMotor::rawEncoderChanged, this, [this, i](int32_t counts, bool valid) {
            emit motorRawEncoderUpdated(i, counts, valid);
        });
        connect(motor, &IMotor::statusChanged, this, [this, i](MotorStatus s) {
            emit motorStatusUpdated(i, s);
            if (m_manualMoveBusy && (s.fault || (s.feedbackValid && s.axisConfigured && !s.enabled)))
                clearManualMoveBusy(s.fault ? QStringLiteral("电机故障") : QStringLiteral("掉使能"));
        });
        connect(motor, &IMotor::faultOccurred, this, [this](int code) {
            emit errorOccurred(QString("电机故障, statusword=0x%1").arg(code, 4, 16, QChar('0')));
            clearManualMoveBusy(QStringLiteral("电机故障"));
            m_coordinator->resetMoveSession();
        });
        connect(motor, &IMotor::errorOccurred, this, [this](const QString& msg) {
            emit errorOccurred(msg);
        });
    }
    if (m_linearAxis) {
        connect(m_linearAxis, &IMotor::positionChanged, this, [this](double p) {
            emit motorPositionUpdated(2, p);
        });
        connect(m_linearAxis, &IMotor::rawEncoderChanged, this, [this](int32_t counts, bool valid) {
            emit motorRawEncoderUpdated(2, counts, valid);
        });
        connect(m_linearAxis, &IMotor::statusChanged, this, [this](MotorStatus s) {
            emit motorStatusUpdated(2, s);
        });
        connect(m_linearAxis, &IMotor::faultOccurred, this, [this](int code) {
            emit errorOccurred(QString("直线步进故障, statusword=0x%1").arg(code, 4, 16, QChar('0')));
        });
        connect(m_linearAxis, &IMotor::errorOccurred, this, [this](const QString& msg) {
            emit errorOccurred(msg);
        });
    }
        connect(m_coordinator, &MotorCoordinator::bothTargetReached, this, &ExperimentRunner::onMotorTargetReached, Qt::UniqueConnection);
    connect(m_coordinator, &MotorCoordinator::zeroSetComplete, this, [this]() {
        m_zeroSet = true;
        m_hasEverSetZero = true;
        emit zeroSetComplete();
    });
    connect(m_coordinator, &MotorCoordinator::syncFault, this, [this]() {
        emit errorOccurred("电机同步故障");
        clearManualMoveBusy(QStringLiteral("同步故障"));
        m_coordinator->resetMoveSession();
    });
    if (m_loadCell) {
        connect(m_loadCell, &ILoadCell::forceRead, this, [this](double r1, double r2, double d1, double d2) {
            m_cachedForce1 = d1; m_cachedForce2 = d2;
            m_f1raw = r1; m_f2raw = r2;
            emit loadCellUpdated(r1, r2, d1, d2);
        });
    }
}

void ExperimentRunner::clearPendingEnable(const QString &why)
{
    const bool had = m_pendingEnable.mask != 0;
    const bool submitted = m_pendingEnable.submitted;
    m_pendingEnable.mask = 0;
    m_pendingEnable.submitted = false;
    m_pendingEnable.clock_started = false;
    m_pendingEnable.seq = 0;
    if (had && !why.isEmpty()) {
        session_log_line(LOG_WARN, "session", "-", qPrintable(why));
        emit errorOccurred(why);
    }
    Q_UNUSED(submitted);
}

void ExperimentRunner::trySubmitPendingEnable()
{
    if (!m_pendingEnable.mask || !m_cycle || !m_busConnected) return;
    if (m_pendingEnable.submitted) return;

    const uint8_t servoBits = (uint8_t)(m_pendingEnable.mask & SERVO_AXIS_MASK);
    BusSnapshot s{};
    const bool have = m_cycle->latest(s);
    /* 8 秒时钟从全部进 OP 之后起算，不含连接阶段的 DC/SAFEOP 等待。 */
    const bool all_op = m_cycle->simMode() || (have && s.all_slaves_op) || (!have && m_busConnected);
    if (!all_op) {
        return;
    }
    if (!m_pendingEnable.clock_started) {
        m_pendingEnable.timer.restart();
        m_pendingEnable.clock_started = true;
        session_log_line(LOG_INFO, "session", "-",
                         "全部进 OP，开始等待 CSP 确认后下发使能（超时 8 秒）");
    }
    const bool expired = m_pendingEnable.timer.isValid()
        && m_pendingEnable.timer.hasExpired(kEnableReadyTimeoutMs);

    bool mode_ok = true;
    if (servoBits) {
        mode_ok = have;
        if (have) {
            for (int i = 0; i < 2; ++i) {
                if ((servoBits & (1u << i)) == 0) continue;
                if (!s.mode_ok[i]) mode_ok = false;
            }
        }
    }

    if (!mode_ok) {
        if (expired) {
            clearPendingEnable(QStringLiteral("使能未执行：全部进 OP 后等待 CSP 模式确认超时（0x6061，8 秒）"));
        }
        return;
    }

    MotionCmd cmd;
    cmd.type = CMD_ENABLE;
    cmd.axis_mask = m_pendingEnable.mask;
    uint32_t seq = 0;
    if (!m_cycle->submit(cmd, &seq)) {
        if (expired) {
            clearPendingEnable(QStringLiteral("使能未执行：命令未能进入队列"));
        }
        return;
    }
    m_pendingEnable.submitted = true;
    m_pendingEnable.seq = seq;
    session_log_line(LOG_INFO, "session", "-", "已下发使能命令");
}

void ExperimentRunner::requestEnable(int axisMask)
{
    const uint8_t m = axisMask < 0 ? systemEnableMask() : (uint8_t)(axisMask & (SERVO_AXIS_MASK | LINEAR_AXIS_BIT));
    if (!m_busConnected || !m_cycle) {
        emit errorOccurred(QStringLiteral("总线未连接，无法使能"));
        return;
    }
    if (!m) {
        emit errorOccurred(QStringLiteral("没有已配置的电机，无法使能"));
        return;
    }
    m_pendingEnable.mask = m;
    m_pendingEnable.submitted = false;
    m_pendingEnable.clock_started = false;
    m_pendingEnable.seq = 0;
    m_pendingEnable.timer.invalidate();
    session_log_line(LOG_INFO, "session", "-",
                     (m & SERVO_AXIS_MASK) ? "收到使能请求，将在全部进 OP 并确认 CSP 后下发"
                                           : "收到直线步进使能请求");
    trySubmitPendingEnable();
}
void ExperimentRunner::requestDisable(int axisMask)
{
    const uint8_t m = axisMask < 0 ? systemEnableMask() : (uint8_t)(axisMask & (SERVO_AXIS_MASK | LINEAR_AXIS_BIT));
    if (!m || !m_busConnected || !m_cycle) return;
    clearPendingEnable();
    abortEstopHome(QStringLiteral("取消使能，回原点已中止"), false);
    clearManualMoveBusy(QStringLiteral("取消使能"));
    m_coordinator->resetMoveSession();
    MotionCmd cmd;
    cmd.type = CMD_DISABLE;
    cmd.axis_mask = m;
    m_cycle->submit(cmd);
}
void ExperimentRunner::requestQuickStop(int axisMask)
{
    const uint8_t m = axisMask < 0 ? systemQuickStopMask() : (uint8_t)(axisMask & (SERVO_AXIS_MASK | LINEAR_AXIS_BIT));
    if (!m) return;
    if (m_estopHome.phase != EstopHomePhase::Idle && m_estopHome.phase != EstopHomePhase::WaitStop)
        abortEstopHome(QStringLiteral("回原点过程被急停打断，已保持快停锁存"), false);
    clearManualMoveBusy(QStringLiteral("急停"));
    m_coordinator->resetMoveSession();
    if (m_cycle) m_cycle->requestQuickStop(m);
    for (auto* ax : m_ecatAxes) {
        if (ax && (m & (1u << ax->index()))) ax->requestQuickStop();
    }
    if (m_linearAxis && (m & LINEAR_AXIS_BIT))
        m_linearAxis->requestQuickStop();
}
void ExperimentRunner::clearQuickStop(int axisMask)
{
    const uint8_t m = axisMask < 0 ? systemQuickStopMask() : (uint8_t)(axisMask & (SERVO_AXIS_MASK | LINEAR_AXIS_BIT));
    if (!m || !m_busConnected || !m_cycle) return;
    MotionCmd cmd;
    cmd.type = CMD_CLEAR_QUICKSTOP;
    cmd.axis_mask = m;
    m_cycle->submit(cmd);
}


void ExperimentRunner::buildDeviceNameMap()
{
    m_slaveToNames.clear();
    const AppJson& app = m_config->appJson();
    for (const auto& bus : app.buses) {
        if (!bus.enabled) continue;
        for (const auto& s : bus.sensors) {
            if (!s.enabled || !s.station) continue;
            m_slaveToNames[static_cast<quint8>(*s.station)].append(
                s.name.isEmpty() ? QString("位移%1").arg(*s.station) : s.name);
        }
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

void ExperimentRunner::setState(ExperimentState s)
{
    if (s != ExperimentState::ManualTest)
        clearManualMoveBusy(QStringLiteral("离开手动模式"));
    m_state = s;
    emit stateChanged(s);
}

void ExperimentRunner::setManualMoveBusy(uint32_t seq)
{
    m_manualMoveSeq = seq;
    if (m_manualMoveBusy) return;
    m_manualMoveBusy = true;
    emit manualMoveBusyChanged(true);
}

void ExperimentRunner::clearManualMoveBusy(const QString &why)
{
    if (!m_manualMoveBusy) return;
    m_manualMoveBusy = false;
    m_manualMoveSeq = 0;
    if (!why.isEmpty())
        session_log_line(LOG_INFO, "session", "-",
                         qPrintable(QString("手动运动锁解除: %1").arg(why)));
    emit manualMoveBusyChanged(false);
}

void ExperimentRunner::onCycleCommandResult(uint32_t seq, uint8_t type, uint8_t ack, uint8_t reason, uint8_t axis_mask)
{
    Q_UNUSED(axis_mask);
    if (m_pendingEnable.mask && m_pendingEnable.submitted && seq == m_pendingEnable.seq && type == CMD_ENABLE) {
        if (ack == ACK_APPLIED || ack == ACK_CONFIRMED) {
            clearPendingEnable();
        } else if (ack == ACK_REJECTED
                   && (reason == REJ_MODE || reason == REJ_DC || reason == REJ_ALLOW_MOTION)) {
            m_pendingEnable.submitted = false;
            m_pendingEnable.seq = 0;
            if (m_pendingEnable.timer.isValid() && m_pendingEnable.timer.hasExpired(kEnableReadyTimeoutMs)) {
                const QString why = QString::fromUtf8(cmd_reject_name(reason));
                clearPendingEnable();
                emit errorOccurred(QStringLiteral("使能未接受：%1").arg(why));
            }
        } else if (ack == ACK_REJECTED || ack == ACK_EXPIRED || ack == ACK_OLD_EPOCH || ack == ACK_TIMEOUT) {
            const QString why = QStringLiteral("%1（%2）")
                .arg(QString::fromUtf8(cmd_ack_name((CmdAck)ack)),
                     QString::fromUtf8(cmd_reject_name(reason)));
            clearPendingEnable();
            emit errorOccurred(QStringLiteral("使能未接受：%1").arg(why));
        }
    }
    if (m_estopHome.phase != EstopHomePhase::Idle && m_estopHome.cmd_sent && seq == m_estopHome.cmd_seq) {
        if (ack == ACK_REJECTED || ack == ACK_EXPIRED || ack == ACK_OLD_EPOCH || ack == ACK_TIMEOUT) {
            abortEstopHome(QString("急停并回原点命令未接受 ack=%1 reason=%2").arg(int(ack)).arg(int(reason)), true);
            return;
        }
    }
    if (!m_manualMoveBusy || seq != m_manualMoveSeq) return;
    if (ack == ACK_REJECTED || ack == ACK_EXPIRED || ack == ACK_OLD_EPOCH || ack == ACK_TIMEOUT) {
        m_coordinator->resetMoveSession();
        const QString why = QString("命令未接受 ack=%1 reason=%2").arg(int(ack)).arg(int(reason));
        emit errorOccurred(QString("同步运动未执行（%1）").arg(why));
        clearManualMoveBusy(why);
    }
}

// ==================== 模式切换 ====================

void ExperimentRunner::enterManualTest()
{
    if (!m_busConnected) return;
    setState(ExperimentState::ManualTest);
}

void ExperimentRunner::enterAutoTest()
{
    if (!m_busConnected) return;
    setState(ExperimentState::AutoTest);
}

void ExperimentRunner::returnToPrep()
{
    if (m_state != ExperimentState::Ready && m_state != ExperimentState::ManualTest
        && m_state != ExperimentState::AutoTest) return;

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

void ExperimentRunner::syncMoveToPosition(double target_mm, quint16 speed, bool allowWhenBusy)
{
    Q_UNUSED(speed);
    if (m_state == ExperimentState::ManualTest && m_manualMoveBusy && !allowWhenBusy) {
        emit errorOccurred("手动运动尚未完成，忽略新的目标点");
        return;
    }
    if (m_cycle && !m_ecatAxes.isEmpty()) {
        bool ok = false;
        int32_t s = m_ecatAxes.first()->toRelativeCounts(target_mm, &ok);
        if (!ok) {
            emit errorOccurred("同步目标超出计数范围");
            return;
        }
        m_coordinator->resetMoveSession();
        MotionCmd cmd;
        cmd.type = CMD_ABSOLUTE;
        cmd.axis_mask = connectedServoMask();
        cmd.value[0] = s;
        cmd.value[1] = s;
        uint32_t seq = 0;
        if (!m_cycle->submit(cmd, &seq)) {
            emit errorOccurred("同步运动命令未能入队");
            return;
        }
        m_coordinator->beginSyncMove();
        if (m_state == ExperimentState::ManualTest)
            setManualMoveBusy(seq);
        return;
    }
    m_coordinator->syncMoveToPosition(target_mm, speed);
}

// ==================== 零点/清零 ====================

void ExperimentRunner::setMotorZero()
{
    if (m_cycle && !m_ecatAxes.isEmpty()) {
        BusSnapshot cur{};
        if (m_cycle->latest(cur)) {
            m_zeroSeqAtRequest[0] = cur.zero_seq[0];
            m_zeroSeqAtRequest[1] = cur.zero_seq[1];
        } else {
            m_zeroSeqAtRequest[0] = 0;
            m_zeroSeqAtRequest[1] = 0;
        }
        MotionCmd cmd;
        cmd.type = CMD_SET_ZERO;
        cmd.axis_mask = connectedServoMask();
        if (!m_cycle->submit(cmd)) {
            emit errorOccurred("归零命令未能入队");
            return;
        }
        m_pendingZeroPersist = true;
        return;
    }
    m_coordinator->syncSetZero();
}

void ExperimentRunner::setLinearZero()
{
    if (!m_cycle || !m_linearAxis) return;
    BusSnapshot cur{};
    if (m_cycle->latest(cur))
        m_linearZeroSeqAtRequest = cur.linear.zero_seq;
    else
        m_linearZeroSeqAtRequest = 0;
    m_pendingLinearZeroPersist = true;
    m_linearAxis->setZero();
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
    if (isEstopHomeRunning()) {
        emit errorOccurred(QStringLiteral("正在急停并回原点，请等待完成后再开始自动实验"));
        return;
    }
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
        syncMoveToPosition(0.0, configuredSpeed(m_config), true);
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
    const int totalSteps = (cfg.stepInterval_mm > 0)
        ? static_cast<int>(std::floor(std::abs(cfg.endPosition_mm) / cfg.stepInterval_mm + 1e-12))
        : 0;
    emit autoProgressUpdated(0, cfg.rounds, 0, totalSteps);
}

bool ExperimentRunner::isAutoExperimentRunning() const
{
    if (isEstopHomeRunning())
        return true;
    if (m_state != ExperimentState::AutoTest)
        return false;

    // 运行中的状态：正在移动或停留等待（不允许切出页面）
    return m_autoSubState == AutoSubState::MovingToTarget ||
           m_autoSubState == AutoSubState::DwellWaiting;
}

bool ExperimentRunner::isEstopHomeRunning() const
{
    return m_estopHome.phase != EstopHomePhase::Idle;
}

QString ExperimentRunner::estopHomePhaseName() const
{
    return estopHomePhaseLabel(m_estopHome.phase);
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
    const int totalSteps = (cfg.stepInterval_mm > 0)
        ? static_cast<int>(std::floor(std::abs(cfg.endPosition_mm) / cfg.stepInterval_mm + 1e-12))
        : 0;
    const double dir = (cfg.endPosition_mm < 0.0) ? -1.0 : 1.0;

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
                syncMoveToPosition(0.0, configuredSpeed(m_config), true);
                resetAutoProgress();
                setState(ExperimentState::Ready);
                return;
            }
            m_loading = true;
            m_autoStep = 1;
        }
    }

    m_currentTarget_mm = m_autoStep * cfg.stepInterval_mm * dir;
    syncMoveToPosition(m_currentTarget_mm, configuredSpeed(m_config), true);
    m_autoSubState = AutoSubState::MovingToTarget;
    emit autoProgressUpdated(m_autoRound + 1, cfg.rounds, m_autoStep, totalSteps);
}

void ExperimentRunner::onMotorTargetReached()
{
    if (m_state == ExperimentState::ManualTest)
        clearManualMoveBusy(QStringLiteral("到位"));
    if (m_estopHome.phase == EstopHomePhase::WaitHome) {
        finishEstopHome(true, QStringLiteral("已回到原点"));
        return;
    }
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
    dp.disp1 = m_cachedDispSensor1;
    dp.disp2 = m_cachedDispSensor2;
    dp.f1_raw = m_f1raw; dp.f1_x = m_f1x; dp.f1_y = m_f1y;
    dp.f2_raw = m_f2raw; dp.f2_x = m_f2x; dp.f2_y = m_f2y;
    QMetaObject::invokeMethod(m_recorder, "recordSnapshot", Qt::QueuedConnection,
                              Q_ARG(DataPoint, dp));
    emit autoStepCompleted(m_currentTarget_mm);

    // 进入下一步
    advanceAutoSequence();
}

void ExperimentRunner::startDispBuses()
{
    stopDispBuses();
    buildDeviceNameMap();
    const AppJson& app = m_config->appJson();
    int idx = 0;
    for (const auto& bus : app.buses) {
        if (!bus.enabled || bus.port.isEmpty()) continue;
        DispBusRuntime rt;
        rt.thread = new QThread();
        rt.anchor = new QObject();
        rt.anchor->moveToThread(rt.thread);
        rt.adapter = new ModbusRtuAdapter();
        rt.adapter->moveToThread(rt.thread);
        rt.thread->start();
        connect(rt.adapter, &ModbusRtuAdapter::deviceTimeout, this, &ExperimentRunner::onAdapterDeviceTimeout);
        connect(rt.adapter, &ModbusRtuAdapter::deviceRecovered, this, &ExperimentRunner::onAdapterDeviceRecovered);
        SerialPortConfig sc;
        sc.portName = bus.port;
        sc.baudRate = bus.baud;
        sc.dataBits = bus.data_bits;
        sc.stopBits = bus.stop_bits;
        sc.parity = bus.parity;
        ModbusConfig mc;
        mc.timeoutMs = bus.response_timeout_ms;
        mc.numberOfRetries = bus.retries;
        bool ok = false;
        QMetaObject::invokeMethod(rt.adapter, [&]() {
            ok = rt.adapter->connectToDevice(sc, mc);
            rt.adapter->setFrameGapMs(bus.frame_gap_ms);
            rt.adapter->setIoTimeout(bus.response_timeout_ms, bus.retries);
        }, Qt::BlockingQueuedConnection);
        if (!ok) {
            session_log_line(LOG_WARN, "disp", "-", qPrintable(QString("位移总线 %1 打开失败").arg(bus.port)));
            rt.thread->quit();
            rt.thread->wait(2000);
            delete rt.adapter;
            delete rt.anchor;
            delete rt.thread;
            continue;
        }
        QVector<PollTask> tasks;
        for (const auto& s : bus.sensors) {
            if (!s.enabled || !s.station) continue;
            DisplacementSensorConfig dc;
            dc.name = s.name;
            dc.slaveId = *s.station;
            auto* disp = new ModbusDisplacementSensor(dc, rt.adapter, this);
            int my = idx++;
            connect(disp, &IDisplacementSensor::displacementRead, this, [this, my](double v) {
                if (my == 0) m_cachedDispSensor1 = v;
                else if (my == 1) m_cachedDispSensor2 = v;
                emit displacementUpdated(my, v);
            });
            m_dispPtrs.append(disp);
            PollTask task;
            task.slaveId = (quint8)dc.slaveId;
            task.startAddress = 0x0037;
            task.count = 2;
            tasks.append(task);
        }
        QMetaObject::invokeMethod(rt.adapter, [ad=rt.adapter, tasks]() {
            ad->setPollingConfig(tasks, 50);
            ad->startPolling();
        }, Qt::QueuedConnection);
        m_dispBuses.append(rt);
    }
}

void ExperimentRunner::stopDispBuses()
{
    for (auto &b : m_dispBuses) {
        if (b.adapter && b.thread && b.thread->isRunning()) {
            QMetaObject::invokeMethod(b.adapter, [ad = b.adapter, an = b.anchor]() {
                ad->stopPolling();
                ad->disconnectDevice();
                delete ad;
                delete an;
            }, Qt::BlockingQueuedConnection);
            b.adapter = nullptr;
            b.anchor = nullptr;
        }
        if (b.thread) {
            b.thread->quit();
            b.thread->wait(2000);
            delete b.thread;
            b.thread = nullptr;
        }
    }
    m_dispBuses.clear();
}

void ExperimentRunner::onLoadCellOverload(int channel, double rawValue)
{
    emit overloadAlarm(channel, rawValue);
}

// ==================== 停止/急停 ====================

void ExperimentRunner::stopExperiment()
{
    m_coordinator->syncStop();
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
    estopAndReturnToOrigin();
}

QString ExperimentRunner::estopHomePhaseLabel(EstopHomePhase p)
{
    switch (p) {
    case EstopHomePhase::Idle: return QStringLiteral("idle");
    case EstopHomePhase::WaitStop: return QStringLiteral("wait-stop");
    case EstopHomePhase::WaitClear: return QStringLiteral("wait-clear");
    case EstopHomePhase::WaitEnable: return QStringLiteral("wait-enable");
    case EstopHomePhase::WaitHome: return QStringLiteral("wait-home");
    }
    return QStringLiteral("idle");
}

bool ExperimentRunner::allEnabledAxesAllowMotion() const
{
    bool any = false;
    for (const auto& ax : m_config->appJson().axes) {
        if (!ax.enabled) continue;
        any = true;
        if (!ax.allow_motion) return false;
    }
    return any;
}

void ExperimentRunner::beginEstopHomePhase(EstopHomePhase phase, qint64 timeout_ms)
{
    m_estopHome.phase = phase;
    m_estopHome.cmd_sent = false;
    m_estopHome.cmd_seq = 0;
    m_estopHome.stable_ticks = 0;
    m_estopHome.have_last[0] = m_estopHome.have_last[1] = false;
    m_estopHome.timeout_ms = timeout_ms;
    m_estopHome.timer.restart();
    session_log_line(LOG_INFO, "session", "-",
                     qPrintable(QString("急停并回原点阶段 %1 timeout=%2ms")
                                .arg(estopHomePhaseLabel(phase)).arg(timeout_ms)));
    emit estopHomePhaseChanged(estopHomePhaseLabel(phase));
}

void ExperimentRunner::finishEstopHome(bool ok, const QString &msg)
{
    if (m_estopHome.phase == EstopHomePhase::Idle) return;
    m_estopHome = EstopHomeState{};
    emit estopHomePhaseChanged(QStringLiteral("idle"));
    if (m_state == ExperimentState::AutoTest)
        setState(ExperimentState::Ready);
    if (ok)
        session_log_line(LOG_INFO, "session", "-", qPrintable(msg));
    else
        session_log_line(LOG_WARN, "session", "-", qPrintable(msg));
    emit estopHomeFinished(ok, msg);
    if (!ok)
        emit errorOccurred(msg);
}

void ExperimentRunner::abortEstopHome(const QString &why, bool keep_quickstop)
{
    if (m_estopHome.phase == EstopHomePhase::Idle) return;
    const bool need_qs = keep_quickstop;
    m_estopHome = EstopHomeState{};
    emit estopHomePhaseChanged(QStringLiteral("idle"));
    if (need_qs && m_cycle) {
        const uint8_t m = systemQuickStopMask();
        if (m) {
            m_cycle->requestQuickStop(m);
            for (auto* ax : m_ecatAxes) {
                if (ax && (m & (1u << ax->index()))) ax->requestQuickStop();
            }
            if (m_linearAxis && (m & LINEAR_AXIS_BIT))
                m_linearAxis->requestQuickStop();
        }
    }
    session_log_line(LOG_WARN, "session", "-", qPrintable(why));
    if (m_state == ExperimentState::AutoTest)
        setState(ExperimentState::Ready);
    emit estopHomeFinished(false, why);
    emit errorOccurred(why);
}

void ExperimentRunner::estopAndReturnToOrigin()
{
    if (isEstopHomeRunning())
        return;
    m_dwellTimer.stop();
    resetAutoProgress();
    m_coordinator->resetMoveSession();
    if (!m_busConnected || !m_cycle) {
        emit errorOccurred(QStringLiteral("设备未连接，无法急停并回原点"));
        return;
    }
    beginEstopHomePhase(EstopHomePhase::WaitStop, 5000);
    requestQuickStop(-1);
}

void ExperimentRunner::pollEstopHome()
{
    if (m_estopHome.phase == EstopHomePhase::Idle) return;
    if (!m_busConnected || !m_cycle) {
        abortEstopHome(QStringLiteral("连接已断开，回原点已中止"), false);
        return;
    }
    if (m_estopHome.timer.isValid() && m_estopHome.timeout_ms > 0
        && m_estopHome.timer.elapsed() > m_estopHome.timeout_ms) {
        abortEstopHome(QStringLiteral("急停并回原点等待超时，已保持快停"), true);
        return;
    }
    BusSnapshot s;
    if (!m_cycle->latest(s)) return;
    const uint8_t servoMask = connectedServoMask();
    const uint8_t qsMask = systemQuickStopMask();
    const uint8_t mask = servoMask; /* 回零、再使能只针对伺服 */
    if (!mask) {
        abortEstopHome(QStringLiteral("没有已启用的电机，已中止回原点"), true);
        return;
    }

    auto each = [&](auto fn) {
        for (int i = 0; i < 2; ++i) {
            if (!(mask & (1u << i))) continue;
            fn(i);
        }
    };

    const bool waitLinear = (qsMask & LINEAR_AXIS_BIT) != 0 && s.linear.configured;

    each([&](int i) {
        if (s.fault[i] && m_estopHome.phase != EstopHomePhase::Idle) {
            /* handled below */
        }
    });
    bool faulted = false;
    each([&](int i) { if (s.fault[i]) faulted = true; });
    if (faulted) {
        abortEstopHome(QStringLiteral("电机故障，回原点已中止并保持快停"), true);
        return;
    }

    switch (m_estopHome.phase) {
    case EstopHomePhase::WaitStop: {
        bool ready = true;
        if (waitLinear) {
            const Cia402State st = cia402_state_from_statusword(s.linear.statusword);
            const bool stopped = s.linear.qs_latched || s.linear.qs_active
                || st == CIA402_QUICK_STOP || st == CIA402_SWITCH_ON_DISABLED
                || !s.linear.operation_enabled;
            if (!stopped) ready = false;
        }
        each([&](int i) {
            const Cia402State st = cia402_state_from_statusword(s.statusword[i]);
            const bool stopped = s.qs_latched[i] || s.qs_active[i]
                || st == CIA402_QUICK_STOP || st == CIA402_SWITCH_ON_DISABLED;
            if (!stopped) ready = false;
            if (!m_estopHome.have_last[i]) {
                m_estopHome.last_actual[i] = s.actual[i];
                m_estopHome.have_last[i] = true;
                ready = false;
            } else if (std::llabs((long long)s.actual[i] - m_estopHome.last_actual[i]) > 2) {
                m_estopHome.last_actual[i] = s.actual[i];
                m_estopHome.stable_ticks = 0;
                ready = false;
            }
        });
        if (!ready) {
            m_estopHome.stable_ticks = 0;
            break;
        }
        ++m_estopHome.stable_ticks;
        if (m_estopHome.stable_ticks < 3) break;
        if (!allEnabledAxesAllowMotion()) {
            abortEstopHome(QStringLiteral("当前配置不允许运动（allowMotion=false），已急停但无法回原点"), true);
            return;
        }
        beginEstopHomePhase(EstopHomePhase::WaitClear, 3000);
        MotionCmd cmd;
        cmd.type = CMD_CLEAR_QUICKSTOP;
        cmd.axis_mask = qsMask; /* 清直线轴锁存，但不在下一步使能它 */
        m_estopHome.cmd_sent = m_cycle->submit(cmd, &m_estopHome.cmd_seq);
        if (!m_estopHome.cmd_sent) {
            abortEstopHome(QStringLiteral("清除快停命令未能入队"), true);
            return;
        }
        break;
    }
    case EstopHomePhase::WaitClear: {
        bool cleared = true;
        each([&](int i) { if (s.qs_latched[i]) cleared = false; });
        if (waitLinear && s.linear.qs_latched) cleared = false;
        if (!cleared) break;
        beginEstopHomePhase(EstopHomePhase::WaitEnable, 5000);
        MotionCmd cmd;
        cmd.type = CMD_ENABLE;
        cmd.axis_mask = servoMask; /* 不自动再使能直线步进 */
        m_estopHome.cmd_sent = m_cycle->submit(cmd, &m_estopHome.cmd_seq);
        if (!m_estopHome.cmd_sent) {
            abortEstopHome(QStringLiteral("重新使能命令未能入队"), true);
            return;
        }
        break;
    }
    case EstopHomePhase::WaitEnable: {
        bool en = true;
        each([&](int i) { if (!s.operation_enabled[i]) en = false; });
        if (!en) break;
        double vmax = 0;
        int32_t max_abs = 0;
        for (const auto& ax : m_config->appJson().axes) {
            if (ax.enabled && ax.max_speed) vmax = std::max(vmax, *ax.max_speed);
        }
        each([&](int i) {
            const int32_t rel = s.actual[i] - s.zero[i];
            max_abs = std::max(max_abs, (int32_t)std::llabs((long long)rel));
        });
        qint64 to = 30000;
        if (vmax > 0)
            to = (qint64)((double)max_abs / vmax * 2000.0) + 3000;
        if (to < 3000) to = 3000;
        if (to > 120000) to = 120000;
        beginEstopHomePhase(EstopHomePhase::WaitHome, to);
        /* 使用轴配置的 maxSpeed（虚拟主轴轨迹限幅），不是更低的实验速度。 */
        syncMoveToPosition(0.0, configuredSpeed(m_config), true);
        break;
    }
    case EstopHomePhase::WaitHome: {
        bool at = true;
        bool any = false;
        const int32_t arrival_tol = app_arrival_tol_counts(m_config->appJson());
        each([&](int i) {
            any = true;
            const int32_t rel = s.actual[i] - s.zero[i];
            if (!(s.at_target[i] || std::llabs((long long)rel) <= arrival_tol))
                at = false;
        });
        if (any && at)
            finishEstopHome(true, QStringLiteral("已回到原点"));
        break;
    }
    case EstopHomePhase::Idle:
        break;
    }
}

void ExperimentRunner::emergencyStopOnly()
{
    requestQuickStop(-1);
    m_dwellTimer.stop();
}

void ExperimentRunner::goHome()
{
    syncMoveToPosition(0.0, configuredSpeed(m_config), true);
}

void ExperimentRunner::emergencyStop()
{
    requestQuickStop(-1);
    m_dwellTimer.stop();
    m_coordinator->resetMoveSession();
    resetAutoProgress();
    if (m_state == ExperimentState::ManualTest || m_state == ExperimentState::AutoTest)
        setState(ExperimentState::Ready);
}

void ExperimentRunner::onEmergencyStopConfirmed()
{
    /* 快停不再隐式回零。 */
    m_coordinator->resetMoveSession();
    resetAutoProgress();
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
    dp.f1_raw = m_f1raw; dp.f1_x = m_f1x; dp.f1_y = m_f1y;
    dp.f2_raw = m_f2raw; dp.f2_x = m_f2x; dp.f2_y = m_f2y;
    dp.extraFields = extraFields;
    QMetaObject::invokeMethod(m_recorder, "recordSnapshot", Qt::QueuedConnection,
                              Q_ARG(DataPoint, dp));
}

// ==================== 新建实验文件 ====================

bool ExperimentRunner::newExperiment(const QString &description)
{
    return m_recorder->openNewFile("./result", description);
}
