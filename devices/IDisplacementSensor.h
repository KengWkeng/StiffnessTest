#ifndef IDISPLACEMENTSENSOR_H
#define IDISPLACEMENTSENSOR_H

#include <QObject>

// 位移传感器接口。位移单位为毫米。
// 硬件清零与读数的寄存器定义见 DisplacementModbusProtocol.h（说明书 0x0036 / 0x0037）。
class IDisplacementSensor : public QObject {
    Q_OBJECT
public:
    explicit IDisplacementSensor(QObject *parent = nullptr) : QObject(parent) {}
    virtual ~IDisplacementSensor() = default;

    // 硬件清零（写保持寄存器 0x0036 = 0x0001）
    virtual void zero() = 0;
    // 异步查询位移（读保持寄存器 0x0037，2 个字）
    virtual void requestDisplacement() = 0;

signals:
    void displacementRead(double value_mm);  // 单位: mm；兼容原界面/实验缓存
    // receiveTimeMs 为适配器打戳的接收时刻；seq 单调递增；valid 为解码成功
    void displacementSample(double value_mm, qint64 receiveTimeMs, quint64 seq, bool valid);
    void zeroComplete();
    // 超时、异常或非法帧。说明书未定义异常码与超时，具体语义见实现注释中的假设。
    void communicationFailed(const QString &reason);
};

#endif // IDISPLACEMENTSENSOR_H
