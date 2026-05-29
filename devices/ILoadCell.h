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
    // 力值单位：牛顿(N)，寄存器原始值(克)已转换为 N
    void forceRead(double rawCh1, double rawCh2,
                   double dispCh1, double dispCh2);
    void overloadAlarm(int channel, double rawValue);
};

#endif // ILOADCELL_H
