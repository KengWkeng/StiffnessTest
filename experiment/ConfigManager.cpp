#include "ConfigManager.h"
#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <algorithm>

ConfigManager::ConfigManager(QObject *parent) : QObject(parent) {}

bool ConfigManager::loadFromFile(const QString &filePath)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        m_lastError = QString("无法打开配置文件: %1").arg(filePath);
        return false;
    }
    QByteArray data = file.readAll();
    file.close();
    m_loadedPath = filePath;

    QJsonParseError parseError;
    QJsonDocument doc = QJsonDocument::fromJson(data, &parseError);
    if (parseError.error != QJsonParseError::NoError) {
        m_lastError = QString("JSON解析错误: %1").arg(parseError.errorString());
        return false;
    }
    QJsonObject root = doc.object();
    if (root.contains("version")) {
        m_app = load_app_json(data);
        if (!m_app.error.isEmpty()) {
            m_lastError = m_app.error;
            return false;
        }
        if (!m_app.ethercat) {
            m_lastError = "配置不是 EtherCAT 方案（缺少 ethercat 段）";
            return false;
        }
        m_presence = {};
        m_presence.motorCount = 0;
        for (const auto& ax : m_app.axes) if (ax.enabled) m_presence.motorCount++;
        m_presence.hasLoadCell = m_app.io.enabled;
        m_presence.dispCount = 0;
        for (const auto& b : m_app.buses) {
            if (!b.enabled) continue;
            for (const auto& s : b.sensors) if (s.enabled) m_presence.dispCount++;
        }
        m_loadedPath = filePath;
        return true;
    }
    m_lastError = "已不再支持旧的 Modbus 电机/力传感器配置，请使用 config/config.ethercat.*.json";
    return false;
}


int ConfigManager::effectiveDwellTimeMs() const
{
    int minDwell = 2 * m_modbus.pollingIntervalMs;
    return std::max(m_experiment.dwellTimeMs, minDwell);
}

double ConfigManager::axisCommandSpeed(int index) const
{
    if (index < 0 || index >= m_app.axes.size()) return 0;
    const auto& ax = m_app.axes[index];
    if (!ax.enabled || !ax.max_speed) return 0;
    return *ax.max_speed;
}
