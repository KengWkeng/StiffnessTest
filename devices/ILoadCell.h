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
    virtual qint32 rawAlarmLimit() const = 0;

signals:
    // rawCh: 原始值（过载保护用） dispCh: 显示值（减去偏移后）
    void forceRead(qint32 rawCh1, qint32 rawCh2,
                   qint32 dispCh1, qint32 dispCh2);
    void overloadAlarm(int channel, qint32 rawValue);
};

#endif // ILOADCELL_H
