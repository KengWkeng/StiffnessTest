#ifndef CONFIGMANAGER_H
#define CONFIGMANAGER_H

#include "ethercat/app_config.h"

#include <QObject>
#include <QString>
#include <QVector>
#include <QJsonObject>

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
};

// 位移传感器配置
struct DisplacementSensorConfig {
    QString name;
    int slaveId = 4;
    bool reverseReading = false;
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
    QString loadedPath() const { return m_loadedPath; }

    // 各配置段访问接口
    SerialPortConfig serialPortConfig() const { return m_serialPort; }
    ModbusConfig modbusConfig() const { return m_modbus; }
    /* 运动命令参考速度：来自对应轴 maxSpeed（单位与轴一致）。 */
    double axisCommandSpeed(int index) const;
    ExperimentConfig autoTestConfig() const { return m_experiment; }
    DevicePresence devicePresence() const { return m_presence; }
    bool isEthercatProfile() const { return m_app.version == 1 && m_app.ethercat; }
    const AppJson& appJson() const { return m_app; }
    /* 将 zeroCounts 写回当前加载的配置，并更新内存中的 AppJson。 */
    bool persistZeroCounts(const int32_t zero[2], QString* error = nullptr);
    bool persistLinearZeroCounts(int32_t zero, QString* error = nullptr);
    bool hasLinearAxis() const { return m_app.has_linear; }
    /* 校验并生效自动实验四参数，原子写回当前加载的配置文件。 */
    bool applyAndPersistAutoTest(const ExperimentConfig& cfg, QString* error = nullptr);
    static ExperimentConfig experimentFromAutoTest(const AutoTestJson& t);
    static AutoTestJson autoTestFromExperiment(const ExperimentConfig& cfg);

    // 校验：停留时间 ≥ 2×轮询周期
    int effectiveDwellTimeMs() const;

private:
    void parseDevicePresence();

    SerialPortConfig m_serialPort;
    ModbusConfig m_modbus;
    ExperimentConfig m_experiment;
    DevicePresence m_presence;
    AppJson m_app;
    QString m_lastError;
    QString m_loadedPath;
};

#endif // CONFIGMANAGER_H
