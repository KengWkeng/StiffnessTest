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

    QJsonParseError parseError;
    QJsonDocument doc = QJsonDocument::fromJson(data, &parseError);
    if (parseError.error != QJsonParseError::NoError) {
        m_lastError = QString("JSON解析错误: %1").arg(parseError.errorString());
        return false;
    }
    QJsonObject root = doc.object();

    // --- 串口配置 ---
    if (root.contains("serialPort")) {
        QJsonObject sp = root["serialPort"].toObject();
        m_serialPort.portName = sp.value("portName").toString("COM3");
        m_serialPort.baudRate = sp.value("baudRate").toInt(115200);
        m_serialPort.dataBits = sp.value("dataBits").toInt(8);
        m_serialPort.stopBits = sp.value("stopBits").toInt(1);
        m_serialPort.parity = sp.value("parity").toString("None");
    }

    // --- Modbus 配置 ---
    if (root.contains("modbus")) {
        QJsonObject mb = root["modbus"].toObject();
        m_modbus.timeoutMs = mb.value("timeoutMs").toInt(500);
        m_modbus.numberOfRetries = mb.value("numberOfRetries").toInt(3);
        m_modbus.pollingIntervalMs = mb.value("pollingIntervalMs").toInt(50);
    }

    // --- 电机配置（数组） ---
    if (root.contains("motors")) {
        for (const auto &v : root["motors"].toArray()) {
            QJsonObject o = v.toObject();
            MotorConfig cfg;
            cfg.name = o.value("name").toString();
            cfg.slaveId = o.value("slaveId").toInt(1);
            cfg.defaultSpeed = o.value("defaultSpeed").toInt(100);
            cfg.defaultDirection = o.value("defaultDirection").toInt(0);
            cfg.pulsesPerRev = o.value("pulsesPerRev").toInt(2500);
            cfg.travelPerRev_mm = o.value("travelPerRev_mm").toDouble(0.25);
            cfg.debugInputLimit_mm = o.value("debugInputLimit_mm").toDouble(60.0);
            cfg.softLimitForward_mm = o.value("softLimitForward_mm").toDouble(50.0);
            cfg.softLimitReverse_mm = o.value("softLimitReverse_mm").toDouble(-50.0);
            m_motors.append(cfg);
        }
    }

    // --- 力传感器配置 ---
    if (root.contains("loadCell")) {
        QJsonObject o = root["loadCell"].toObject();
        m_loadCell.slaveId = o.value("slaveId").toInt(3);
        m_loadCell.reverseCh1 = o.value("reverseCh1").toBool(false);
        m_loadCell.reverseCh2 = o.value("reverseCh2").toBool(false);
        m_loadCell.rawAlarmLimit = static_cast<qint32>(o.value("rawAlarmLimit").toInt(1000000));
    }

    // --- 位移传感器配置（数组） ---
    if (root.contains("displacementSensors")) {
        for (const auto &v : root["displacementSensors"].toArray()) {
            QJsonObject o = v.toObject();
            DisplacementSensorConfig cfg;
            cfg.name = o.value("name").toString();
            cfg.slaveId = o.value("slaveId").toInt(4);
            cfg.reverseReading = o.value("reverseReading").toBool(false);
            m_dispSensors.append(cfg);
        }
    }

    // --- 实验配置 ---
    if (root.contains("experiment")) {
        QJsonObject o = root["experiment"].toObject();
        m_experiment.endPosition_mm = o.value("endPosition_mm").toDouble(5.0);
        m_experiment.stepInterval_mm = o.value("stepInterval_mm").toDouble(1.0);
        m_experiment.rounds = o.value("rounds").toInt(3);
        m_experiment.dwellTimeMs = o.value("dwellTimeMs").toInt(2000);
        m_experiment.sampleIntervalMs = o.value("sampleIntervalMs").toInt(50);
        m_experiment.homingBeforeStart = o.value("homingBeforeStart").toBool(true);
    }

    // --- 数据记录配置 ---
    if (root.contains("dataRecording")) {
        QJsonObject o = root["dataRecording"].toObject();
        m_dataRecording.format = o.value("format").toString("csv");
        m_dataRecording.outputDir = o.value("outputDir").toString("./experiment_data");
        m_dataRecording.autoNameByTimestamp = o.value("autoNameByTimestamp").toBool(true);
    }

    parseDevicePresence();
    return true;
}

void ConfigManager::parseDevicePresence()
{
    m_presence.motorCount = m_motors.size();
    m_presence.hasLoadCell = (m_loadCell.slaveId > 0);
    m_presence.dispCount = m_dispSensors.size();
}

int ConfigManager::effectiveDwellTimeMs() const
{
    int minDwell = 2 * m_modbus.pollingIntervalMs;
    return std::max(m_experiment.dwellTimeMs, minDwell);
}
