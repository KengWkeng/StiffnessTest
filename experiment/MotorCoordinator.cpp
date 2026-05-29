#include "MotorCoordinator.h"
#include "devices/IMotor.h"

MotorCoordinator::MotorCoordinator(QObject *parent) : QObject(parent) {}

void MotorCoordinator::setMotors(QList<IMotor*> motors)
{
    m_motors = motors;
    for (auto *m : m_motors) {
        connect(m, &IMotor::targetReached,
                this, &MotorCoordinator::onMotorTargetReached);
        connect(m, &IMotor::zeroSetComplete,
                this, &MotorCoordinator::onMotorZeroSetComplete);
        connect(m, &IMotor::faultOccurred, this, [this](int) {
            emit syncFault();
        });
    }
}

void MotorCoordinator::syncMoveToPosition(double target_mm, quint16 speed)
{
    if (m_motors.isEmpty()) return;
    m_pendingReached = m_motors.size();
    for (auto *m : m_motors)
        m->moveToPosition(target_mm, speed);
}

void MotorCoordinator::syncStop()
{
    for (auto *m : m_motors) m->stop();
}

void MotorCoordinator::syncEmergencyStop()
{
    for (auto *m : m_motors) m->emergencyStop();
}

void MotorCoordinator::syncSetZero()
{
    if (m_motors.isEmpty()) return;
    m_pendingZero = m_motors.size();
    for (auto *m : m_motors) m->setZero();
}

void MotorCoordinator::onMotorTargetReached()
{
    if (--m_pendingReached <= 0) {
        m_pendingReached = 0;
        emit bothTargetReached();
    }
}

void MotorCoordinator::onMotorZeroSetComplete()
{
    if (--m_pendingZero <= 0) {
        m_pendingZero = 0;
        emit zeroSetComplete();
    }
}
