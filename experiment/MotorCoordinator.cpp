#include "MotorCoordinator.h"
#include "devices/IMotor.h"

MotorCoordinator::MotorCoordinator(QObject *parent) : QObject(parent) {}

void MotorCoordinator::resetMoveSession()
{
    // 废弃当前移动会话，防止旧的 targetReached 信号影响下一次实验
    m_pendingReached = 0;
    m_moveConfirmed = false;
    m_runningMotors.clear();
}

void MotorCoordinator::setMotors(QList<IMotor*> motors)
{
    m_motors = motors;
    for (auto *m : m_motors) {
        connect(m, &IMotor::targetReached,
                this, &MotorCoordinator::onMotorTargetReached);
        connect(m, &IMotor::zeroSetComplete,
                this, &MotorCoordinator::onMotorZeroSetComplete);
        connect(m, &IMotor::statusChanged,
                this, &MotorCoordinator::onMotorStatusChanged);
        connect(m, &IMotor::faultOccurred, this, [this](int) {
            emit syncFault();
        });
    }
}

void MotorCoordinator::beginSyncMove()
{
    if (m_motors.isEmpty()) return;
    m_pendingReached = m_motors.size();
    m_moveConfirmed = true; /* 不再要求先观察到 running，避免 50ms 快照漏掉短行程 */
    m_runningMotors.clear();
}

void MotorCoordinator::syncMoveToPosition(double target_mm, quint16 speed)
{
    if (m_motors.isEmpty()) return;
    beginSyncMove();
    for (auto *m : m_motors)
        m->moveToPosition(target_mm, speed);
}

void MotorCoordinator::syncStop()
{
    for (auto *m : m_motors) {
        if (m) m->stop();
    }
}

void MotorCoordinator::syncEmergencyStop()
{
    for (auto *m : m_motors) {
        if (m) m->emergencyStop();
    }
}

void MotorCoordinator::syncSetZero()
{
    if (m_motors.isEmpty()) return;
    m_pendingZero = m_motors.size();
    for (auto *m : m_motors) m->setZero();
}

void MotorCoordinator::onMotorTargetReached()
{
    // pending 被 resetMoveSession() 清零后，旧的 targetReached 会被丢弃
    if (m_pendingReached > 0) {
        if (--m_pendingReached <= 0) {
            m_pendingReached = 0;
            m_moveConfirmed = false;
            emit bothTargetReached();
        }
    }
}

void MotorCoordinator::onMotorStatusChanged(MotorStatus status)
{
    if (m_moveConfirmed) return;

    if (status.running) {
        auto *motor = qobject_cast<IMotor*>(sender());
        if (motor) {
            m_runningMotors.insert(motor);
            if (m_runningMotors.size() >= m_motors.size()) {
                m_moveConfirmed = true;
            }
        }
    }
}

void MotorCoordinator::onMotorZeroSetComplete()
{
    if (--m_pendingZero <= 0) {
        m_pendingZero = 0;
        emit zeroSetComplete();
    }
}
