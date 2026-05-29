#ifndef MOTORCOORDINATOR_H
#define MOTORCOORDINATOR_H

#include <QObject>
#include <QList>

class IMotor;

// 双电机同步编排器 — Thread 1 纯软逻辑，不包含 Modbus 代码
class MotorCoordinator : public QObject {
    Q_OBJECT
public:
    explicit MotorCoordinator(QObject *parent = nullptr);

    void setMotors(QList<IMotor*> motors);
    int motorCount() const { return m_motors.size(); }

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

private:
    QList<IMotor*> m_motors;
    int m_pendingReached = 0;  // 等待到位的电机计数
    int m_pendingZero = 0;     // 等待零点完成的电机计数
};

#endif // MOTORCOORDINATOR_H
