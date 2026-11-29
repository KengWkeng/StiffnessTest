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
        m_experiment = experimentFromAutoTest(m_app.auto_test);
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


bool ConfigManager::persistZeroCounts(const int32_t zero[2], QString* error)
{
    QString err;
    if (m_loadedPath.isEmpty()) {
        err = "尚未加载配置，无法写回 zeroCounts";
        if (error) *error = err;
        m_lastError = err;
        return false;
    }
    if (!save_axis_zero_counts(m_loadedPath, zero, err)) {
        if (error) *error = err;
        m_lastError = err;
        return false;
    }
    for (int i = 0; i < m_app.axes.size() && i < 2; ++i)
        m_app.axes[i].zero_counts = zero[i];
    return true;
}


ExperimentConfig ConfigManager::experimentFromAutoTest(const AutoTestJson& at)
{
    ExperimentConfig c;
    c.endPosition_mm = at.end_position;
    c.stepInterval_mm = at.step_interval;
    c.rounds = at.rounds;
    c.dwellTimeMs = at.dwell_time_ms;
    return c;
}

AutoTestJson ConfigManager::autoTestFromExperiment(const ExperimentConfig& cfg)
{
    AutoTestJson t;
    t.end_position = cfg.endPosition_mm;
    t.step_interval = cfg.stepInterval_mm;
    t.rounds = cfg.rounds;
    t.dwell_time_ms = cfg.dwellTimeMs;
    return t;
}

bool ConfigManager::applyAndPersistAutoTest(const ExperimentConfig& cfg, QString* error)
{
    AutoTestJson t = autoTestFromExperiment(cfg);
    QString verr = validate_auto_test(t, m_app);
    if (!verr.isEmpty()) {
        m_lastError = verr;
        if (error) *error = verr;
        return false;
    }
    if (m_loadedPath.isEmpty()) {
        const QString err = QStringLiteral("尚未加载配置文件，无法写回自动实验参数");
        m_lastError = err;
        if (error) *error = err;
        return false;
    }
    QString err;
    if (!save_auto_test_config(m_loadedPath, t, err)) {
        m_lastError = err;
        if (error) *error = err;
        return false;
    }
    m_app.auto_test = t;
    m_experiment = experimentFromAutoTest(t);
    return true;
}


bool ConfigManager::persistLinearZeroCounts(int32_t zero, QString* error)
{
    QString err;
    if (m_loadedPath.isEmpty()) {
        err = QStringLiteral("尚未加载配置，无法写回直线轴 zeroCounts");
        if (error) *error = err;
        m_lastError = err;
        return false;
    }
    if (!save_linear_zero_counts(m_loadedPath, zero, err)) {
        if (error) *error = err;
        m_lastError = err;
        return false;
    }
    m_app.linear.zero_counts = zero;
    return true;
}
