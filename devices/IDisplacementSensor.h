#ifndef IDISPLACEMENTSENSOR_H
#define IDISPLACEMENTSENSOR_H

#include <QObject>

// 位移传感器纯虚接口
class IDisplacementSensor : public QObject {
    Q_OBJECT
public:
    explicit IDisplacementSensor(QObject *parent = nullptr) : QObject(parent) {}
    virtual ~IDisplacementSensor() = default;

    // Modbus 硬件清零（写寄存器 0x0800 = 0xAB56）
    virtual void zero() = 0;
    // 异步查询
    virtual void requestDisplacement() = 0;

signals:
    void displacementRead(double value_mm);  // 单位: mm
    void zeroComplete();
};

#endif // IDISPLACEMENTSENSOR_H
