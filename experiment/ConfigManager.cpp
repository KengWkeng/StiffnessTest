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
    if (!doc.isObject()) {
        m_lastError = "配置根节点必须是对象";
        return false;
    }
    QJsonObject root = doc.object();
    if (root.contains("profileMode") || root.contains("ethercat") || root.contains("schemaVersion")) {
        HardwareInventory inventory;
        if (!HardwareInventory::parse(root, inventory, m_lastError)) return false;
        m_inventory = inventory;
        m_ethercatProfile = true;
        m_serialPort = SerialPortConfig{};
        m_serialPort.portName.clear();
        m_motors.clear();
        m_dispSensors.clear();
        m_loadCell = LoadCellConfig{};
        m_loadCell.slaveId = 0;
        m_presence = DevicePresence{}; // 此处只表示旧串口设备，绝非 EtherCAT 在线状态。
        m_lastError.clear();
        return true;
    }
    m_ethercatProfile = false;
    m_inventory = HardwareInventory{};
    m_serialPort = SerialPortConfig{};
    m_modbus = ModbusConfig{};
    m_loadCell = LoadCellConfig{};
    m_loadCell.slaveId = 0; // 未声明力设备不能因默认 slaveId=3 变成存在。
    m_experiment = ExperimentConfig{};
    m_motors.clear();
    m_dispSensors.clear();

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
        m_loadCell.rawAlarmLimit = o.value("rawAlarmLimit").toDouble(9800.0);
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
    if (root.contains("autoTest")) {
        QJsonObject o = root["autoTest"].toObject();
        m_experiment.endPosition_mm = o.value("endPosition_mm").toDouble(5.0);
        m_experiment.stepInterval_mm = o.value("stepInterval_mm").toDouble(1.0);
        m_experiment.rounds = o.value("rounds").toInt(3);
        m_experiment.dwellTimeMs = o.value("dwellTimeMs").toInt(2000);
    }

    m_lastError.clear();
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
