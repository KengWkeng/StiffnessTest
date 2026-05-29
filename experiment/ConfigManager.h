#ifndef CONFIGMANAGER_H
#define CONFIGMANAGER_H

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

// 电机配置
struct MotorConfig {
    QString name;
    int slaveId = 1;
    int defaultSpeed = 100;
    int defaultDirection = 0;
    double travelPerRev_mm = 0.25;
    double debugInputLimit_mm = 60.0;
    double softLimitForward_mm = 50.0;
    double softLimitReverse_mm = -50.0;

    // 脉冲常数：2500 pulses/rev / 0.25 mm/rev = 10000 pulses/mm（最小分度 0.0001mm）
    static constexpr double kPulsesPerMm = 10000.0;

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
    qint32 rawAlarmLimit = 1000000;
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
    int sampleIntervalMs = 50;
    bool homingBeforeStart = true;
};

// 数据记录配置
struct DataRecordingConfig {
    QString format = "csv";
    QString outputDir = "./result";
    bool autoNameByTimestamp = true;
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

    // 各配置段访问接口
    SerialPortConfig serialPortConfig() const { return m_serialPort; }
    ModbusConfig modbusConfig() const { return m_modbus; }
    QVector<MotorConfig> motorConfigs() const { return m_motors; }
    LoadCellConfig loadCellConfig() const { return m_loadCell; }
    QVector<DisplacementSensorConfig> displacementSensorConfigs() const { return m_dispSensors; }
    ExperimentConfig experimentConfig() const { return m_experiment; }
    DataRecordingConfig dataRecordingConfig() const { return m_dataRecording; }
    DevicePresence devicePresence() const { return m_presence; }

    // 校验：停留时间 ≥ 2×轮询周期
    int effectiveDwellTimeMs() const;

private:
    void parseDevicePresence();

    SerialPortConfig m_serialPort;
    ModbusConfig m_modbus;
    QVector<MotorConfig> m_motors;
    LoadCellConfig m_loadCell;
    QVector<DisplacementSensorConfig> m_dispSensors;
    ExperimentConfig m_experiment;
    DataRecordingConfig m_dataRecording;
    DevicePresence m_presence;
    QString m_lastError;
};

#endif // CONFIGMANAGER_H
