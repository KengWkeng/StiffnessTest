#include "ConfigurationDocument.h"
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonParseError>

ConfigurationDocument::ConfigurationDocument(QObject *parent) : QObject(parent)
{
}

bool ConfigurationDocument::load(const QString &path, QString &error)
{
    if (m_locked) {
        error = tr("采集运行中不能替换配置，请先停止采集。");
        return false;
    }
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        error = file.errorString();
        return false;
    }
    QJsonParseError parseError;
    const auto json = QJsonDocument::fromJson(file.readAll(), &parseError);
    HardwareInventory candidate;
    if (parseError.error != QJsonParseError::NoError || !json.isObject()) {
        error = tr("配置不是有效JSON对象：%1").arg(parseError.errorString());
        return false;
    }
    if (!HardwareInventory::parse(json.object(), candidate, error))
        return false;

    // 只有完整验证通过后才替换原文档，失败不能破坏当前可用配置。
    m_inventory = candidate;
    m_path = QFileInfo(path).absoluteFilePath();
    m_loaded = true;
    m_modified = false;
    error.clear();
    emit documentChanged();
    return true;
}

bool ConfigurationDocument::saveAs(const QString &path, QString &error)
{
    if (!m_loaded || m_locked) {
        error = tr("尚未加载配置，或采集正在运行。");
        return false;
    }
    HardwareInventory checked;
    if (!HardwareInventory::parse(m_inventory.document, checked, error))
        return false;

    // 只允许新建文件，保留现场原件；NewOnly防止检查后被其他进程抢占覆盖。
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::NewOnly)) {
        error = tr("不能新建配置（不覆盖已有文件）：%1").arg(file.errorString());
        return false;
    }
    const auto bytes = QJsonDocument(checked.document).toJson(QJsonDocument::Indented);
    if (file.write(bytes) != bytes.size() || !file.flush()) {
        error = tr("配置写盘失败：%1").arg(file.errorString());
        file.close();
        file.remove(); // 仅清理本次以NewOnly成功创建的不完整副本。
        return false;
    }
    file.close();
    m_path = QFileInfo(path).absoluteFilePath();
    m_modified = false;
    error.clear();
    emit documentChanged();
    return true;
}

bool ConfigurationDocument::setPlanning(const QString &axisId, const QJsonObject &planning,
                                        QString &error)
{
    if (!m_loaded || m_locked || m_inventory.document.value("schemaVersion").toInt() != 2) {
        error = tr("仅可编辑空闲状态下的schema2配置；旧配置不自动迁移或授予就绪。");
        return false;
    }
    auto root = m_inventory.document;
    auto axes = root.value("axes").toArray();
    bool found = false;
    for (int i = 0; i < axes.size(); ++i) {
        auto axis = axes[i].toObject();
        if (axis.value("id").toString() == axisId) {
            axis["planning"] = planning;
            axes[i] = axis;
            found = true;
            break;
        }
    }
    if (!found) {
        error = tr("轴不存在，不创建假设备或自动绑定。");
        return false;
    }
    root["axes"] = axes;
    HardwareInventory candidate;
    if (!HardwareInventory::parse(root, candidate, error))
        return false;
    m_inventory = candidate;
    m_modified = true;
    error.clear();
    emit documentChanged();
    return true;
}

HardwareInventory ConfigurationDocument::inventory() const { return m_inventory; }
QString ConfigurationDocument::path() const { return m_path; }
bool ConfigurationDocument::isLoaded() const { return m_loaded; }
bool ConfigurationDocument::isModified() const { return m_modified; }
bool ConfigurationDocument::isLocked() const { return m_locked; }

void ConfigurationDocument::setLocked(bool locked)
{
    if (m_locked == locked)
        return;
    m_locked = locked;
    emit lockChanged(locked);
}
