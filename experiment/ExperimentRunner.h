#ifndef EXPERIMENTRUNNER_H
#define EXPERIMENTRUNNER_H

#include <QObject>
#include <QTimer>
#include <QElapsedTimer>
#include <QSet>
#include <QPointer>
#include <limits>
#include "hal/ModbusTypes.h"
#include "ConfiguredMotionPlanning.h"
#include "OfflineMotionBackend.h"

class ConfigManager;
#ifdef BENCH_HAS_RUNTIME
class RuntimeClient;
#endif
class ModbusRtuAdapter;
class MotorCoordinator;
class DataRecorder;
class IMotor;
class ILoadCell;
class IDisplacementSensor;
class ModbusDisplacementSensor;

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

    // 初始化：创建设备实例 + 硬件初始化
    bool initialize(ModbusRtuAdapter *adapter);

    // 动态目标仍由原业务提供；仅准备轨迹，不发送目标或改变运动许可。
    motion::PlanResult prepareConfiguredMove(int axisIndex, double startMm, double targetMm) const;

    // 仅供显式离线调用；不会连接设备、授予就绪或写入真实反馈缓存。
    // 原按钮调用同一Runner；只有显式模拟profile可建立虚拟拍装配。
    bool activateGuiSimulation();
    bool guiSimulationEnabled() const;
    bool guiSimulationBusy() const;
    QString simulationLogPath() const { return m_simulationLogPath; }
    void deactivateGuiSimulation();
    void selectOfflineMotionMode(OfflineMotionMode mode);
    bool setSimulationStartPositions(const QMap<int, double> &startsMm);
    OfflineMotionResult completeSimulatedMove();
    OfflineMotionResult cancelSimulatedMove();
    motion::Result rotateSimulationSession();
    OfflineMotionResult lastSimulationResult() const { return m_lastSimulation; }

    // 显式运行时入口；未指定socket时维持原离线行为。
    bool connectRuntime(const QString &socketPath);

    // 模式切换
    void enterManualTest();
    void enterAutoTest();
    void returnToPrep();

    // 运动命令（PREP模式：单电机独立控制）
    void moveMotor(int motorIndex, double target_mm, quint16 speed);
    // 运动命令（MANUAL/AUTO模式：双电机同步）
    void syncMoveToPosition(double target_mm, quint16 speed);

    // 设置零点 / 传感器清零
    void setMotorZero();
    void setLoadCellZero();
    void zeroDisplacementSensors();

    // 实验控制
    void startAutoExperiment();
    void stopExperiment();
    void stopAllMotors();
    void stopAutoAndReturn();
    void emergencyStop();
    void emergencyStopOnly();
    void goHome();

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
    bool motorsAtZeroPosition(double toleranceMm = 0.05) const;  // 所有电机是否都在零点附近
    MotorCoordinator *coordinator() const { return m_coordinator; }
    QList<IMotor*> motors() const { return m_motorPtrs; }
    ILoadCell *loadCell() const { return m_loadCell; }
    QList<IDisplacementSensor*> displacementSensors() const { return m_dispPtrs; }
    DataRecorder *recorder() const { return m_recorder; }

signals:
    void simulationEvent(const QString &record);
    void simulationReferenceUpdated(int axis, double commandMm, const QString &state);
    void simulationCommandResult(const OfflineMotionResult &result);
    void stateChanged(ExperimentState newState);
    void zeroSetComplete();
    void motorStatusUpdated(int motorIndex, MotorStatus status);
    void motorPositionUpdated(int motorIndex, double pos_mm);
    void loadCellUpdated(double raw1, double raw2, double disp1, double disp2);
    void displacementUpdated(int sensorIndex, double value_mm);
    void overloadAlarm(int channel, double rawValue);
    void autoProgressUpdated(int round, int totalRounds, int step, int totalSteps);
    void autoStepCompleted(double pos_mm);
    void errorOccurred(const QString &msg);
    void deviceOffline(const QString &deviceName, quint8 slaveId);
    void deviceOnline(const QString &deviceName, quint8 slaveId);
    void allDevicesOnlineChanged(bool allOnline); // 用于状态灯

private slots:
    void onMotorTargetReached();
    void onLoadCellOverload(int channel, double rawValue);
    void onDwellTimerTimeout();
    void onEmergencyStopConfirmed();

private:
    bool rejectHardwareOperation();
    void publishSimulation(const OfflineMotionResult &result);
    void advanceGuiSimulation();
    void logSimulation(const QString &text);
    bool m_runtimeSelected=false;
    bool m_runtimeActive=false;
#ifdef BENCH_HAS_RUNTIME
    RuntimeClient *m_runtimeClient=nullptr;
#endif
    QTimer m_simulationTimer; // GUI owner，只驱动虚拟拍，不是实时硬件定时器。
    QString m_simulationLogPath;
    bool m_simulationLogReady = false;
    OfflineMotionBackend m_offlineMotion;
    OfflineMotionResult m_lastSimulation;
    void setState(ExperimentState s);
    void buildPollingList();
    void startPolling();
    void advanceAutoSequence();

    // 自动实验会话重置（打断、停止、返回Prep、新开始前必须调用）
    // 会清零所有 round/step/loading 状态，并发射进度信号让UI显示“未开始”
    void resetAutoProgress();

    ConfigManager *m_config;
    ModbusRtuAdapter *m_adapter = nullptr;
    MotorCoordinator *m_coordinator = nullptr;
    DataRecorder *m_recorder = nullptr;
    QThread *m_recorderThread = nullptr;  // DataRecorder 工作线程，手动管理生命周期

    // 设备实例（实现对象已随 Adapter 在调用线程中运行）
    QList<IMotor*> m_motorPtrs;
    ILoadCell *m_loadCell = nullptr;
    QList<IDisplacementSensor*> m_dispPtrs;
    QMap<int, QPointer<ModbusDisplacementSensor>> m_displacementSlots;
    double latestDisplacementMm(int index) const;

    // 状态
    ExperimentState m_state = ExperimentState::Idle;
    bool m_zeroSet = false;           // 当前是否已设置零点
    bool m_hasEverSetZero = false;    // 程序生命周期内是否曾经设置过零点（用于解除首次锁定）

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
    double m_cachedDispSensor1 = std::numeric_limits<double>::quiet_NaN();  // mm
    double m_cachedDispSensor2 = std::numeric_limits<double>::quiet_NaN();  // mm

    // 设备名称映射（slaveId → 名称列表）和离线状态追踪
    QHash<quint8, QStringList> m_slaveToNames;
    QSet<quint8> m_offlineSlaves;

    void buildDeviceNameMap();
    void onAdapterDeviceTimeout(quint8 slaveId);
    void onAdapterDeviceRecovered(quint8 slaveId);
    void emitAllOnlineState();
};

#endif // EXPERIMENTRUNNER_H
