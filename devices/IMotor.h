#ifndef IMOTOR_H
#define IMOTOR_H

#include <QObject>
#include "hal/ModbusTypes.h"

// 电机纯虚接口 — 所有电机实现必须实现此接口
class IMotor : public QObject {
    Q_OBJECT
public:
    explicit IMotor(QObject *parent = nullptr) : QObject(parent) {}
    virtual ~IMotor() = default;

    // 生命周期 — 硬件初始化（写方向/速度/限位停车，上电一次性）
    virtual void initialize() = 0;

    // 运动命令
    virtual void moveToPosition(double target_mm, quint16 speed, bool relative = false) = 0;
    virtual void stop() = 0;          // Bit5 常规停止
    virtual void emergencyStop() = 0; // Bit6 急停
    virtual void clearEmergency() = 0; // 写 0x00 清除急停位，恢复可接受命令状态

    // 零点设置（复合操作：回零35→触发→等待→写软限位→使能）
    virtual void setZero() = 0;

    // 异步查询（结果通过信号返回）
    virtual void requestStatus() = 0;
    virtual void requestPosition() = 0;
    virtual void requestSpeed() = 0;

    // 配置访问
    virtual double softLimitForwardMm() const = 0;
    virtual double softLimitReverseMm() const = 0;
    virtual double debugInputLimitMm() const = 0;

signals:
    void targetReached();
    void statusChanged(MotorStatus status);
    void positionChanged(double pos_mm);
    void speedChanged(qint16 speed);
    void faultOccurred(int alarmCode);
    void zeroSetComplete();
    void stopped();
    void emergencyStopped();
    void errorOccurred(QString msg);
};

#endif // IMOTOR_H
