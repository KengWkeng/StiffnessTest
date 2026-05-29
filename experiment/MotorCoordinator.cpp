#include "MotorCoordinator.h"
#include "devices/IMotor.h"
#include <QDebug>

MotorCoordinator::MotorCoordinator(QObject *parent) : QObject(parent) {}

void MotorCoordinator::resetMoveSession()
{
    ++m_currentMoveVersion;
    m_pendingReached = 0;
    m_moveConfirmed = false;
    m_runningMotors.clear();
    qDebug() << "[MotorCoord] resetMoveSession -> version now" << m_currentMoveVersion;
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

    ++m_currentMoveVersion;           // 版本号递增，实现彻底的 move 隔离
    m_pendingReached = m_motors.size();
    m_moveConfirmed = false;
    m_runningMotors.clear();

    qDebug() << "[MotorCoord] syncMoveTo" << target_mm << "mm, version=" << m_currentMoveVersion
             << "pending=" << m_pendingReached;

    for (auto *m : m_motors)
        m->moveToPosition(target_mm, speed);
}

void MotorCoordinator::syncStop()
{
    qDebug() << "[MotorCoord] syncStop (also resetting move session)";
    resetMoveSession();
    for (auto *m : m_motors) m->stop();
}

void MotorCoordinator::syncEmergencyStop()
{
    qDebug() << "[MotorCoord] syncEmergencyStop (also resetting move session)";
    resetMoveSession();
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
    // 只有当 pending > 0 且本次移动已确认进入运行态时才处理
    // - pending 重置后，旧实验的滞后 targetReached 信号会被直接丢弃（版本隔离核心）
    // - m_moveConfirmed 确保只接受“当前这次 move”真正开始后的信号
    bool willAccept = (m_pendingReached > 0 && m_moveConfirmed);
    qDebug() << "[MotorCoord] onMotorTargetReached: pending=" << m_pendingReached
             << "confirmed=" << m_moveConfirmed << "willAccept=" << willAccept;

    if (willAccept) {
        if (--m_pendingReached <= 0) {
            m_pendingReached = 0;
            m_moveConfirmed = false;   // 关键：完成后立即复位，为下一次移动做准备
            emit bothTargetReached();
            qDebug() << "[MotorCoord]   --> bothTargetReached emitted, version was" << m_currentMoveVersion;
        }
    }
    // pending == 0 或 !m_moveConfirmed 时的信号（包括跨实验的旧信号）全部丢弃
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
                qDebug() << "[MotorCoord] moveConfirmed set to TRUE (all motors running)";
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
