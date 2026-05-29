#ifndef MOTORCOORDINATOR_H
#define MOTORCOORDINATOR_H

#include <QObject>
#include <QList>
#include <QSet>
#include "hal/ModbusTypes.h"

class IMotor;

// 双电机同步编排器 — Thread 1 纯软逻辑，不包含 Modbus 代码
class MotorCoordinator : public QObject {
    Q_OBJECT
public:
    explicit MotorCoordinator(QObject *parent = nullptr);

    void setMotors(QList<IMotor*> motors);
    int motorCount() const { return m_motors.size(); }

    quint64 currentMoveVersion() const { return m_currentMoveVersion; } // 便于调试：当前移动版本号

    // 显式废弃当前进行中的同步移动会话（不发任何电机指令）
    // 效果：版本号递增 + pending 清零 + moveConfirmed 复位
    // 用于打断、急停、停止实验、再次开始等场景，防止旧 targetReached 信号污染新实验
    void resetMoveSession();

    // 特殊场景使用：强制认为当前 move 已经“开始运行”（跳过 status.running 确认）
    // 主要用于“启动前安全回零”等我们明确知道会很快有 targetReached 的情况，
    // 避免因为电机没来得及报 running 就报到位，导致 bothTargetReached 被丢弃。
    void forceMoveConfirmed();

    // 同步控制 — 所有电机同时执行
    void syncMoveToPosition(double target_mm, quint16 speed);
    void syncStop();
    void syncEmergencyStop();
    void syncSetZero();   // 对全部电机逐一设零点

signals:
    void bothTargetReached();  // 所有电机到位
    void zeroSetComplete();    // 所有电机零点设置完成
    void syncFault();

private slots:
    void onMotorTargetReached();
    void onMotorZeroSetComplete();
    void onMotorStatusChanged(MotorStatus status);

private:
    QList<IMotor*> m_motors;

    quint64 m_currentMoveVersion = 0;   // 当前移动版本号（每次 syncMoveToPosition 自增，用于隔离旧信号）

    int m_pendingReached = 0;  // 等待到位的电机计数
    int m_pendingZero = 0;     // 等待零点完成的电机计数

    bool m_moveConfirmed = false;       // 所有电机均已确认进入运行态
    QSet<IMotor*> m_runningMotors;      // 已确认进入运行态的电机集合
};

#endif // MOTORCOORDINATOR_H
