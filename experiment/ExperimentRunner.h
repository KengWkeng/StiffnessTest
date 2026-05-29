#ifndef EXPERIMENTRUNNER_H
#define EXPERIMENTRUNNER_H

#include <QObject>
#include <QTimer>
#include <QElapsedTimer>
#include <QSet>
#include "hal/ModbusTypes.h"

class ConfigManager;
class ModbusRtuAdapter;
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

    // 初始化：创建设备实例 + 硬件初始化
    bool initialize(ModbusRtuAdapter *adapter);

    // 模式切换
    void enterManualTest();
    void enterAutoTest();
    void returnToPrep();

    // 运动命令（PREP模式：单电机独立控制）
    void moveMotor(int motorIndex, double target_mm, quint16 speed);
    void stopMotor(int motorIndex);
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

    // 数据采集（手动模式）
    void manualCapture(const QVector<QPair<QString, QString>> &extraFields);

    // 新建实验文件
    bool newExperiment(const QString &description);

    // 访问器
    ExperimentState state() const { return m_state; }
    bool isZeroSet() const { return m_zeroSet; }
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
    void loadCellUpdated(double raw1, double raw2, double disp1, double disp2);
    void displacementUpdated(int sensorIndex, qint32 value);
    void overloadAlarm(int channel, double rawValue);
    void autoProgressUpdated(int round, int totalRounds, int step, int totalSteps);
    void autoStepCompleted(double pos_mm);
    void errorOccurred(const QString &msg);

private slots:
    void onMotorTargetReached();
    void onLoadCellOverload(int channel, double rawValue);
    void onDwellTimerTimeout();
    void onEmergencyStopConfirmed();

private:
    void setState(ExperimentState s);
    void buildPollingList();
    void startPolling();
    void advanceAutoSequence();

    ConfigManager *m_config;
    ModbusRtuAdapter *m_adapter = nullptr;
    MotorCoordinator *m_coordinator = nullptr;
    DataRecorder *m_recorder = nullptr;
    QThread *m_recorderThread = nullptr;  // DataRecorder 工作线程，手动管理生命周期

    // 设备实例（实现对象已随 Adapter 在调用线程中运行）
    QList<IMotor*> m_motorPtrs;
    ILoadCell *m_loadCell = nullptr;
    QList<IDisplacementSensor*> m_dispPtrs;

    // 状态
    ExperimentState m_state = ExperimentState::Idle;
    bool m_zeroSet = false;

    // 自动测试状态
    AutoSubState m_autoSubState = AutoSubState::Idle;
    int m_autoRound = 0;
    int m_autoStep = 0;
    double m_currentTarget_mm = 0.0;
    bool m_loading = true;  // true=加载, false=卸载
    QTimer m_dwellTimer;

    // 急停确认状态（等待轮询确认电机停止后再回零）
    bool m_emergencyStopPending = false;
    QSet<int> m_emergencyMotorsConfirmed;

    // 传感器数据流最新值缓存（由轮询信号持续更新，采集时即为当前时刻最新值）
    double m_cachedForce1 = 0.0;
    double m_cachedForce2 = 0.0;
    qint32 m_cachedDispSensor1 = 0;
    qint32 m_cachedDispSensor2 = 0;
};

#endif // EXPERIMENTRUNNER_H
