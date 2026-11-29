#ifndef EXPERIMENTRUNNER_H
#define EXPERIMENTRUNNER_H

#include <QObject>
#include <cstdint>
#include <QString>
#include <QTimer>
#include <QElapsedTimer>
#include <QSet>
#include "devices/MotorStatus.h"

class ConfigManager;
class ModbusRtuAdapter;
class EthercatCycle;
class EthercatAxis;
class EthercatLinearAxis;
class EthercatLoadCell;
class QThread;
class MotorCoordinator;
class DataRecorder;
class IMotor;
class ILoadCell;
class IDisplacementSensor;

// 实验状态枚举
enum class ExperimentState {
    Idle, Init, Prep, Ready, ManualTest, AutoTest, Error
};

// 自动测试子状态
enum class AutoSubState {
    Idle, MovingToTarget, DwellWaiting, Completed
};

class ExperimentRunner : public QObject {
    Q_OBJECT
public:
    explicit ExperimentRunner(ConfigManager *config, QObject *parent = nullptr);
    ~ExperimentRunner() override;

    /* 连接/断开总线：非阻塞。成功由 busReady 通知，失败由 busFailed / lastInitError。 */
    bool connectBus(ModbusRtuAdapter *adapter);
    void disconnectBus();
    bool busConnected() const { return m_busConnected; }
    bool busConnecting() const { return m_busConnecting; }
    bool busStopping() const { return m_busStopping; }
    QString lastInitError() const { return m_initError; }
    uint8_t connectedAxisMask() const;      /* 仅两路伺服 */
    uint8_t connectedServoMask() const { return connectedAxisMask(); }
    uint8_t systemEnableMask() const;
    uint8_t systemQuickStopMask() const;
    EthercatLinearAxis* linearAxis() const { return m_linearAxis; }

    void requestEnable(int axisMask = -1);
    void requestDisable(int axisMask = -1);
    void requestQuickStop(int axisMask = -1);
    void clearQuickStop(int axisMask = -1);
    void cancelConnect();

    // 模式切换
    void enterManualTest();
    void enterAutoTest();
    void returnToPrep();

    // 运动命令（PREP模式：单电机独立控制）
    void moveMotor(int motorIndex, double target_mm, quint16 speed);
    // 运动命令（MANUAL/AUTO模式：双电机同步）
    /* allowWhenBusy：回零等安全操作可替换进行中的目标，但界面仍保持锁定直到新运动结束。 */
    void syncMoveToPosition(double target_mm, quint16 speed, bool allowWhenBusy = false);
    bool isManualMoveBusy() const { return m_manualMoveBusy; }

    // 设置零点 / 传感器清零
    void setMotorZero();
    void setLinearZero();
    void setLoadCellZero();
    void zeroDisplacementSensors();

    // 实验控制
    void startAutoExperiment();
    void stopExperiment();
    void stopAllMotors();
    void stopAutoAndReturn();          /* 兼容旧名，转调 estopAndReturnToOrigin */
    void estopAndReturnToOrigin();     /* 中止自动实验：急停确认刹停后以 maxSpeed 回原点 */
    void emergencyStop();      /* 快停 + 停自动序列，不隐式回零；会打断回原点流程 */
    void emergencyStopOnly();  /* 仅快停；若正在回原点则中止并保持快停锁存 */
    void goHome();             /* 运动到软件零点，不暗含使能 */

    // 数据采集（手动模式）
    void manualCapture(const QVector<QPair<QString, QString>> &extraFields);

    // 新建实验文件
    bool newExperiment(const QString &description);

    // 访问器
    ExperimentState state() const { return m_state; }
    bool isZeroSet() const { return m_zeroSet; }
    bool hasEverSetZero() const { return m_hasEverSetZero; }  // 程序运行期间是否设置过至少一次零点

    // 保护机制相关
    bool isAutoExperimentRunning() const;   // 自动实验是否正在运行中（不允许切页）
    bool isEstopHomeRunning() const;
    QString estopHomePhaseName() const;
    bool motorsAtZeroPosition(double toleranceMm = 0.05) const;  // 所有电机是否都在零点附近
    MotorCoordinator *coordinator() const { return m_coordinator; }
    QList<IMotor*> motors() const { return m_motorPtrs; }
    ILoadCell *loadCell() const { return m_loadCell; }
    QList<IDisplacementSensor*> displacementSensors() const { return m_dispPtrs; }
    DataRecorder *recorder() const { return m_recorder; }

signals:
    void stateChanged(ExperimentState newState);
    void zeroSetComplete();
    void motorStatusUpdated(int motorIndex, MotorStatus status);
    void motorPositionUpdated(int motorIndex, double pos_mm);
    void motorRawEncoderUpdated(int motorIndex, int32_t counts, bool valid);
    void loadCellUpdated(double raw1, double raw2, double disp1, double disp2);
    void displacementUpdated(int sensorIndex, double value_mm);
    void overloadAlarm(int channel, double rawValue);
    void autoProgressUpdated(int round, int totalRounds, int step, int totalSteps);
    void autoStepCompleted(double pos_mm);
    void errorOccurred(const QString &msg);
    void deviceOffline(const QString &deviceName, quint8 slaveId);
    void deviceOnline(const QString &deviceName, quint8 slaveId);
    void allDevicesOnlineChanged(bool allOnline);
    void busReady();
    void busFailed(const QString &msg);
    void busDisconnected();
    void manualMoveBusyChanged(bool busy);
    void estopHomePhaseChanged(QString phase);
    void estopHomeFinished(bool ok, QString message);

private slots:
    void onMotorTargetReached();
    void onLoadCellOverload(int channel, double rawValue);
    void onDwellTimerTimeout();
    void onEmergencyStopConfirmed();
    void onBusPhaseChanged(int phase);
    void onCycleSnapshotTick();
    void onCycleLogLine(const QString &text);
    void onCycleCommandResult(uint32_t seq, uint8_t type, uint8_t ack, uint8_t reason, uint8_t axis_mask);

private:
    void setState(ExperimentState s);
    void advanceAutoSequence();

    // 自动实验会话重置（打断、停止、返回Prep、新开始前必须调用）
    // 会清零所有 round/step/loading 状态，并发射进度信号让UI显示“未开始”
    void resetAutoProgress();

    ConfigManager *m_config;
    ModbusRtuAdapter *m_adapter = nullptr;
    EthercatCycle *m_cycle = nullptr;
    QList<EthercatAxis*> m_ecatAxes;
    EthercatLinearAxis *m_linearAxis = nullptr;
    EthercatLoadCell *m_ecatLoad = nullptr;
    QString m_initError;
    bool m_ethercatProfile = false;
    bool m_busConnected = false;
    bool m_busConnecting = false;
    bool m_busStopping = false;
    int m_cleanupGen = 0;
    bool m_signalsWired = false;
    struct DispBusRuntime {
        QThread *thread = nullptr;
        QObject *anchor = nullptr;
        ModbusRtuAdapter *adapter = nullptr;
    };
    QList<DispBusRuntime> m_dispBuses;
    void startDispBuses();
    void stopDispBuses();
    MotorCoordinator *m_coordinator = nullptr;
    DataRecorder *m_recorder = nullptr;
    QThread *m_recorderThread = nullptr;  // DataRecorder 工作线程，手动管理生命周期

    // 设备实例（实现对象已随 Adapter 在调用线程中运行）
    QList<IMotor*> m_motorPtrs;
    ILoadCell *m_loadCell = nullptr;
    QList<IDisplacementSensor*> m_dispPtrs;

    // 状态
    ExperimentState m_state = ExperimentState::Idle;
    bool m_zeroSet = false;           // 当前是否已设置零点
    bool m_hasEverSetZero = false;    // 程序生命周期内是否曾经设置过零点（用于解除首次锁定）
    bool m_pendingZeroPersist = false;
    uint32_t m_zeroSeqAtRequest[2] = {0, 0};
    bool m_pendingLinearZeroPersist = false;
    uint32_t m_linearZeroSeqAtRequest = 0;

    /* 连接后 0x6061 可能尚未确认，使能先排队，就绪后再下发，避免按钮看起来点了没反应。 */
    struct PendingEnable {
        uint8_t mask = 0;
        bool submitted = false;
        bool clock_started = false; /* 从全部进 OP 之后才起算 8 秒 */
        uint32_t seq = 0;
        QElapsedTimer timer;
    } m_pendingEnable;
    void trySubmitPendingEnable();
    void clearPendingEnable(const QString &why = QString());
    static constexpr qint64 kEnableReadyTimeoutMs = 8000;

    bool m_manualMoveBusy = false;
    uint32_t m_manualMoveSeq = 0;
    void setManualMoveBusy(uint32_t seq);
    void clearManualMoveBusy(const QString &why = QString());

    enum class EstopHomePhase {
        Idle,
        WaitStop,
        WaitClear,
        WaitEnable,
        WaitHome
    };
    struct EstopHomeState {
        EstopHomePhase phase = EstopHomePhase::Idle;
        bool cmd_sent = false;
        uint32_t cmd_seq = 0;
        int stable_ticks = 0;
        int32_t last_actual[2] = {0, 0};
        bool have_last[2] = {false, false};
        QElapsedTimer timer;
        qint64 timeout_ms = 0;
    } m_estopHome;
    void pollEstopHome();
    void beginEstopHomePhase(EstopHomePhase phase, qint64 timeout_ms);
    void finishEstopHome(bool ok, const QString &msg);
    void abortEstopHome(const QString &why, bool keep_quickstop);
    bool allEnabledAxesAllowMotion() const;
    static QString estopHomePhaseLabel(EstopHomePhase p);

    // ============================================================
    // 自动实验状态机（Auto Experiment State Machine）
    // ============================================================
    // 设计目标：
    // 1. 任何打断都必须通过 resetAutoProgress() 清进度状态。
    // 2. 启动新自动实验前，如果物理位置不在0，必须先执行一次安全回零。
    // 3. 硬件零点设置后不会失效，returnToPrep 仅切换控制模式，不强制清除零点状态。
    //
    // 当前子状态（可进一步演进为更显式的 AutoPhase 枚举）：
    //   Idle           - 等待 start
    //   MovingToTarget - 正在移动到目标位置（正式步 或 启动前回零）
    //   DwellWaiting   - 到位后停留计时中
    //
    // 主要转换：
    //   startAutoExperiment() → [位置检查] → Pre-return-to-zero? → advance()
    //   onMotorTargetReached() + !preStartPending → start dwell
    //   onDwellTimerTimeout() → record → advance()
    //   advance() 内部根据 loading 标志在加载/卸载间切换，轮次结束时回0并Ready
    //   任何 stop 路径 → resetAutoProgress() + coordinator.reset + Ready
    // ============================================================
    AutoSubState m_autoSubState = AutoSubState::Idle;
    int m_autoRound = 0;
    int m_autoStep = 0;
    double m_currentTarget_mm = 0.0;
    bool m_loading = true;  // true=加载, false=卸载
    QTimer m_dwellTimer;

    // 启动前安全检查：如果当前位置不是0，必须先回零后再开始正式实验
    bool m_preStartReturnToZeroPending = false;

    // 最后已知各电机位置（用于零点保护和启动前检查）
    QVector<double> m_lastMotorPositions;

    // 急停确认状态（等待轮询确认电机停止后再回零）
    bool m_emergencyStopPending = false;
    QSet<int> m_emergencyMotorsConfirmed;

    // 传感器数据流最新值缓存（由轮询信号持续更新，采集时即为当前时刻最新值）
    double m_cachedForce1 = 0.0;
    double m_cachedForce2 = 0.0;
    double m_f1raw = 0, m_f1x = 0, m_f1y = 0, m_f2raw = 0, m_f2x = 0, m_f2y = 0;
    double m_cachedDispSensor1 = 0.0;  // mm
    double m_cachedDispSensor2 = 0.0;  // mm

    // 设备名称映射（slaveId → 名称列表）和离线状态追踪
    QHash<quint8, QStringList> m_slaveToNames;
    QSet<quint8> m_offlineSlaves;

    void buildDeviceNameMap();
    void onAdapterDeviceTimeout(quint8 slaveId);
    void onAdapterDeviceRecovered(quint8 slaveId);
    void emitAllOnlineState();
    void wireDeviceSignals();
    void requestBusStop(const char *why);
    void finishBusCleanup(bool failed, const QString &why);
    void teardownBusObjects();
};

#endif // EXPERIMENTRUNNER_H
