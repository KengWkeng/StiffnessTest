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

void MotorCoordinator::syncMoveToPosition(double target_mm, quint16 speed)
{
    if (m_motors.isEmpty()) return;

    m_pendingReached = m_motors.size();
    m_moveConfirmed = false;
    m_runningMotors.clear();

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
    // 只有当 pending > 0 且本次移动已确认进入运行态时才处理
    // pending 被 resetMoveSession() 重置后，旧实验的滞后 targetReached 信号会被直接丢弃
    if (m_pendingReached > 0 && m_moveConfirmed) {
        if (--m_pendingReached <= 0) {
            m_pendingReached = 0;
            m_moveConfirmed = false;   // 完成后立即复位，防止后续旧信号再次触发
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
