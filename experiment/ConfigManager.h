#ifndef CONFIGMANAGER_H
#define CONFIGMANAGER_H

#include <QObject>
#include <QString>
#include <QVector>
#include <QJsonObject>
#include "HardwareInventory.h"
#include "HardwareReadiness.h"

// 串口配置
struct SerialPortConfig {
    QString portName = "COM3";
    int baudRate = 115200;
    int dataBits = 8;
    int stopBits = 1;
    QString parity = "None";
};

// Modbus 通信配置
struct ModbusConfig {
    int timeoutMs = 500;
    int numberOfRetries = 3;
    int pollingIntervalMs = 50;
    int interFrameDelayMs = 0; // 新位移协议配置至少30ms，交给现有Qt RTU适配器应用。
};

// 电机配置
struct MotorConfig {
    QString name;
    int slaveId = 1;
    int defaultSpeed = 100;
    int defaultDirection = 0;
    double debugInputLimit_mm = 60.0;
    double softLimitForward_mm = 50.0;
    double softLimitReverse_mm = -50.0;

    // 脉冲常数：25000 pulses/rev / 0.25 mm/rev = 100000 pulses/mm（最小分度 0.00001mm）
    static constexpr double kPulsesPerMm = 100000.0;

    double mmToPulses(double mm) const {
        return mm * kPulsesPerMm;
    }
    double pulsesToMm(qint32 pulses) const {
        return pulses / kPulsesPerMm;
    }
};

// 力传感器配置
struct LoadCellConfig {
    int slaveId = 3;
    bool reverseCh1 = false;
    bool reverseCh2 = false;
    double rawAlarmLimit = 9800.0;  // N (原始寄存器值 g/1000*9.8)
};

// 位移传感器配置
struct DisplacementSensorConfig {
    QString name;
    int slaveId = 0; // 0=未配置，不向广播地址发读请求。
    bool reverseReading = false;
    int schemaVersion = 0;
    QString rawUnit;
    QString unit;
    QString wordOrder;
    bool enabled = false;
    int maxSampleAgeMs = 0;
    bool validate(QString &error) const;
    bool ready(QString &error) const;
};

// 实验配置
struct ExperimentConfig {
    double endPosition_mm = 5.0;
    double stepInterval_mm = 1.0;
    int rounds = 3;
    int dwellTimeMs = 2000;
};

// 硬件存在性标志（部分硬件加载）
struct DevicePresence {
    int motorCount = 0;
    bool hasLoadCell = false;
    int dispCount = 0;
};

class ConfigManager : public QObject {
    Q_OBJECT
public:
    explicit ConfigManager(QObject *parent = nullptr);

    // 从 JSON 文件加载配置
    bool loadFromFile(const QString &filePath);
    QString lastError() const { return m_lastError; }

    bool isEthercatProfile() const { return m_ethercatProfile; }
    HardwareInventory hardwareInventory() const { return m_inventory; }
    HardwareReadiness hardwareReadiness() const { return assessHardwareReadiness(m_inventory); }

    // 各配置段访问接口
    SerialPortConfig serialPortConfig() const { return m_serialPort; }
    ModbusConfig modbusConfig() const { return m_modbus; }
    QVector<MotorConfig> motorConfigs() const { return m_motors; }
    LoadCellConfig loadCellConfig() const { return m_loadCell; }
    QVector<DisplacementSensorConfig> displacementSensorConfigs() const { return m_dispSensors; }
    ExperimentConfig autoTestConfig() const { return m_experiment; }
    DevicePresence devicePresence() const { return m_presence; }

    // 校验：停留时间 ≥ 2×轮询周期
    int effectiveDwellTimeMs() const;

private:
    void parseDevicePresence();

    bool m_ethercatProfile = false;
    HardwareInventory m_inventory;
    SerialPortConfig m_serialPort;
    ModbusConfig m_modbus;
    QVector<MotorConfig> m_motors;
    LoadCellConfig m_loadCell;
    QVector<DisplacementSensorConfig> m_dispSensors;
    ExperimentConfig m_experiment;
    DevicePresence m_presence;
    QString m_lastError;
};

#endif // CONFIGMANAGER_H
