#include "ConfigManager.h"
#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <algorithm>
#include <cmath>
#include <QSet>

namespace {
bool intRange(const QJsonValue &v, int lo, int hi)
{
    return v.isDouble() && std::isfinite(v.toDouble()) && v.toDouble()==std::floor(v.toDouble()) && v.toDouble()>=lo && v.toDouble()<=hi;
}
// 沿用serialPort/modbus/displacementSensors这三个既有配置段，不另建管理器或总线模型。
bool displacementConfig(const QJsonObject &root, QVector<DisplacementSensorConfig> &sensors,
                        SerialPortConfig &serial, ModbusConfig &bus, QString &error)
{
    if (!root.contains("displacementSensors")) return true;
    auto fail=[&](const QString &e){error=e;return false;};
    if (!root.value("displacementSensors").isArray()) return fail("displacementSensors必须是数组");
    const auto entries=root.value("displacementSensors").toArray();
    if (entries.isEmpty()) return true;
    if (!root.value("serialPort").isObject() || !root.value("modbus").isObject()) return fail("位移需显式配置既有serialPort/modbus段");
    const auto sp=root.value("serialPort").toObject(), mb=root.value("modbus").toObject();
    if (!(sp.value("portName").isNull() || sp.value("portName").isString()) ||
        sp.value("baudRate")!=QJsonValue(38400) || sp.value("dataBits")!=QJsonValue(8) ||
        sp.value("stopBits")!=QJsonValue(1) || sp.value("parity")!=QJsonValue("None")) return fail("新位移协议要求显式38400/8N1，portName可为null待配置");
    serial.portName=sp.value("portName").toString(); serial.baudRate=38400;
    if (serial.portName.trimmed()!=serial.portName) return fail("portName不允许前后空白");
    if (!intRange(mb.value("interFrameDelayMs"),30,60000) || !intRange(mb.value("pollingIntervalMs"),30,60000) ||
        !intRange(mb.value("timeoutMs"),1,60000) || !intRange(mb.value("numberOfRetries"),0,10)) return fail("位移需显式帧间隔>=30ms、轮询/超时/重试上限");
    bus.interFrameDelayMs=mb.value("interFrameDelayMs").toInt();bus.pollingIntervalMs=mb.value("pollingIntervalMs").toInt();
    bus.timeoutMs=mb.value("timeoutMs").toInt();bus.numberOfRetries=mb.value("numberOfRetries").toInt();
    if (bus.pollingIntervalMs<bus.interFrameDelayMs) return fail("轮询间隔不能小于帧间隔");
    QSet<QString> names;
    QSet<int> stations;
    // 仍共享原串口适配器；不能与该总线上已声明的旧电机/力设备占用同一站号。
    for (const auto &motor : root.value("motors").toArray())
        stations.insert(motor.toObject().value("slaveId").toInt(1));
    if (root.contains("loadCell"))
        stations.insert(root.value("loadCell").toObject().value("slaveId").toInt(3));
    for (const auto &entry:entries) {
        if (!entry.isObject()) return fail("位移设备配置必须是对象");
        const auto o=entry.toObject();
        const QSet<QString> allowed{"name","slaveId","reverseReading","schemaVersion","rawUnit","unit","wordOrder","enabled","maxSampleAgeMs"};
        for(auto i=o.begin();i!=o.end();++i)if(!allowed.contains(i.key()))return fail("不支持的位移旧参数/字段: "+i.key());
        if (!o.value("name").isString() || !o.value("reverseReading").isBool() || !o.value("enabled").isBool() ||
            !(o.value("slaveId").isNull() || intRange(o.value("slaveId"),1,247)) ||
            !(o.value("maxSampleAgeMs").isNull() || intRange(o.value("maxSampleAgeMs"),1,60000))) return fail("位移名称/开关/站号/新鲜度字段缺失或非法；站号仅1..247或null");
        DisplacementSensorConfig c;c.name=o.value("name").toString();c.slaveId=o.value("slaveId").toInt(0);
        c.reverseReading=o.value("reverseReading").toBool();c.enabled=o.value("enabled").toBool();
        if(o.value("schemaVersion")!=QJsonValue(1))return fail("位移配置需显式schemaVersion=1；旧设备配置不再推断兼容");
        c.schemaVersion=1;c.rawUnit=o.value("rawUnit").toString();c.unit=o.value("unit").toString();
        c.wordOrder=o.value("wordOrder").toString();c.maxSampleAgeMs=o.value("maxSampleAgeMs").toInt();
        if (!c.validate(error)) return false;
        if(names.contains(c.name) || (c.slaveId && stations.contains(c.slaveId)))return fail("位移名称/站号重复");
        names.insert(c.name);if(c.slaveId)stations.insert(c.slaveId);
        if(c.enabled && serial.portName.isEmpty())return fail("位移启用前必须明确串口，不能采用默认COM3");
        sensors.append(c);
    }
    return true;
}
}
bool DisplacementSensorConfig::validate(QString &error) const
{
    if(name.trimmed().isEmpty() || name.trimmed()!=name || schemaVersion!=1 || rawUnit!="0.1um" || unit!="mm" || wordOrder!="ABCD" ||
       slaveId<0 || slaveId>247 || maxSampleAgeMs<0 || maxSampleAgeMs>60000 || (enabled && (!slaveId || !maxSampleAgeMs))) {
        error="位移需新版version1、0.1um→mm、ABCD字序；启用需有效站号/新鲜度阈值";return false;
    }
    error.clear();return true;
}
bool DisplacementSensorConfig::ready(QString &error) const
{
    if(!validate(error))return false;
    if(!enabled){error="位移采集未启用";return false;}
    return true;
}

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
    QVector<DisplacementSensorConfig> displacement;
    SerialPortConfig displacementSerial;
    ModbusConfig displacementBus;
    if (!displacementConfig(root,displacement,displacementSerial,displacementBus,m_lastError)) return false;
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

    // 位移沿用原配置来源；新协议预先校验成功后一次提交，不保留旧解码分支。
    m_dispSensors=displacement;
    if(!displacement.isEmpty()) {m_serialPort=displacementSerial;m_modbus=displacementBus;}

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
    m_presence.dispCount = 0;
    for(const auto &c:m_dispSensors)if(c.enabled)++m_presence.dispCount;
}

int ConfigManager::effectiveDwellTimeMs() const
{
    int minDwell = 2 * m_modbus.pollingIntervalMs;
    return std::max(m_experiment.dwellTimeMs, minDwell);
}
