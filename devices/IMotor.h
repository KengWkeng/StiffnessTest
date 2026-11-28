#ifndef IMOTOR_H
#define IMOTOR_H

#include <QObject>
#include <cstdint>
#include "devices/MotorStatus.h"

class IMotor : public QObject {
    Q_OBJECT
public:
    explicit IMotor(QObject *parent = nullptr) : QObject(parent) {}
    virtual ~IMotor() = default;

    virtual void initialize() = 0;

    virtual void moveToPosition(double target, quint16 speed, bool relative = false) = 0;
    virtual void requestEnable() = 0;
    virtual void requestDisable() = 0;
    virtual void requestQuickStop() = 0;
    virtual void clearQuickStop() = 0;
    virtual void stop() = 0;           /* 软件取消使能 */
    virtual void emergencyStop() = 0;  /* 快停，不是 STO */
    virtual void clearEmergency() = 0; /* 解除快停锁存，不自动再使能 */

    virtual void setZero() = 0;        /* 软件零点（显示偏移），不是 CiA402 回零 */

    virtual void requestStatus() = 0;
    virtual void requestPosition() = 0;
    virtual void requestSpeed() = 0;

    virtual double softLimitForwardMm() const = 0;
    virtual double softLimitReverseMm() const = 0;
    virtual double debugInputLimitMm() const = 0;
    virtual int32_t targetWindowCounts() const { return 2; }

signals:
    void targetReached();
    void statusChanged(MotorStatus status);
    void positionChanged(double pos);
    void speedChanged(qint16 speed);
    void faultOccurred(int alarmCode);
    void zeroSetComplete();
    void stopped();
    void emergencyStopped();
    void errorOccurred(QString msg);
    void rawEncoderChanged(int32_t counts, bool valid);
};


#endif // IMOTOR_H
