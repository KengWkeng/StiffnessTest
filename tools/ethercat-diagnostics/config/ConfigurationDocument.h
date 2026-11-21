#ifndef CONFIGURATIONDOCUMENT_H
#define CONFIGURATIONDOCUMENT_H

#include "experiment/HardwareInventory.h"
#include <QObject>

// 配置文档只负责加载、验证和另存；设备事实不由界面编辑或推断。
class ConfigurationDocument : public QObject
{
    Q_OBJECT
public:
    explicit ConfigurationDocument(QObject *parent = nullptr);
    bool load(const QString &path, QString &error);
    bool saveAs(const QString &path, QString &error);
    bool setPlanning(const QString &axisId, const QJsonObject &planning, QString &error);
    HardwareInventory inventory() const;
    QString path() const;
    bool isLoaded() const;
    bool isModified() const;
    bool isLocked() const;
    void setLocked(bool locked);

signals:
    void documentChanged();
    void lockChanged(bool locked);

private:
    HardwareInventory m_inventory;
    QString m_path;
    bool m_loaded = false;
    bool m_modified = false;
    bool m_locked = false;
};
#endif // CONFIGURATIONDOCUMENT_H
