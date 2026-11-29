#ifndef MOTORCOORDINATOR_H
#define MOTORCOORDINATOR_H

#include <QObject>
#include <QList>
#include <QSet>
#include "devices/MotorStatus.h"

class IMotor;

// 双电机同步编排器 — Thread 1 纯软逻辑，不包含 Modbus 代码
class MotorCoordinator : public QObject {
    Q_OBJECT
public:
    explicit MotorCoordinator(QObject *parent = nullptr);

    void setMotors(QList<IMotor*> motors);
    int motorCount() const { return m_motors.size(); }

    // 废弃当前同步移动会话（清 pending + moveConfirmed），防止旧 targetReached 信号污染下一次实验
    void resetMoveSession();
    void beginSyncMove();  /* 登记一次同步运动，等待全部到位 */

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

    int m_pendingReached = 0;  // 等待到位的电机计数
    int m_pendingZero = 0;     // 等待零点完成的电机计数

    bool m_moveConfirmed = false;       // 所有电机均已确认进入运行态
    QSet<IMotor*> m_runningMotors;      // 已确认进入运行态的电机集合
};

#endif // MOTORCOORDINATOR_H
