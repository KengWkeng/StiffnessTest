#ifndef ILOADCELL_H
#define ILOADCELL_H

#include <QObject>

// 力传感器纯虚接口
class ILoadCell : public QObject {
    Q_OBJECT
public:
    explicit ILoadCell(QObject *parent = nullptr) : QObject(parent) {}
    virtual ~ILoadCell() = default;

    // 软件置零 — 记录当前原始值作为偏移量
    virtual void setZero() = 0;
    // 异步查询
    virtual void requestForce() = 0;
    // 配置访问
    virtual double rawAlarmLimit() const = 0;

signals:
    // EtherCAT AE0830：raw 为电流 mA，disp 为 N（10 mA=0 N，20 mA=500 kg×9.8=4900 N，软件置零后再减偏移）
    void forceRead(double rawCh1, double rawCh2,
                   double dispCh1, double dispCh2);
    void overloadAlarm(int channel, double rawValue);
};

#endif // ILOADCELL_H
