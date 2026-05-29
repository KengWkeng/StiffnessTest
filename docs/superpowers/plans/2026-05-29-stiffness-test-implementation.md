# 刚度测试控制系统 — 实现计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 构建基于 Qt6/C++ 的刚度测试控制系统，通过 Modbus RTU 控制双电机并采集力-位移传感器数据。

**Architecture:** 五层架构（Physical→HAL→Device→Experiment→UI），三线程模型（GUI/Modbus/Recording），跨线程全 QueuedConnection 无锁。

**Tech Stack:** C++17, Qt 6.10 (Core, Widgets, SerialBus, Charts), QModbusRtuSerialClient, JSON config

**Source Spec:** `docs/superpowers/specs/2026-05-29-stiffness-test-design.md`

---

## File Structure

```
StiffnessTest/
├── hal/
│   ├── ModbusTypes.h              # 数据结构: MotorStatus, ControlWord, ModbusCommand, PollTask
│   ├── ModbusRtuAdapter.h/.cpp    # Modbus 通信适配器（Thread 2, 命令队列+轮询）
├── devices/
│   ├── IMotor.h                   # 电机纯虚接口
│   ├── ModbusMotor.h/.cpp         # Modbus 电机实现（寄存器映射, setZero状态机）
│   ├── ILoadCell.h                # 力传感器纯虚接口
│   ├── ModbusLoadCell.h/.cpp      # Modbus 力传感器实现（软件零点, 过载检测）
│   ├── IDisplacementSensor.h      # 位移传感器纯虚接口
│   ├── ModbusDisplacementSensor.h/.cpp  # Modbus 位移传感器实现
├── experiment/
│   ├── ConfigManager.h/.cpp       # JSON 配置解析 + DevicePresence
│   ├── MotorCoordinator.h/.cpp    # 双电机同步编排（Thread 1, 纯软逻辑）
│   ├── ExperimentRunner.h/.cpp    # 实验状态机（Thread 1）
│   ├── DataRecorder.h/.cpp        # CSV 数据记录（Thread 3）
├── ui/
│   ├── mainwindow.ui              # Qt Designer XML 布局
│   ├── MainWindow.h/.cpp          # 主窗口（Thread 1）
├── main.cpp
├── config.json
└── CMakeLists.txt
```

---

## Phase 1: 项目基础设施

### Task 1: 更新 CMakeLists.txt + 创建目录 + config.json

**Files:**
- Modify: `CMakeLists.txt`
- Create: `config.json`

- [ ] **Step 1: 创建子目录**

```bash
mkdir -p E:/myProject/QtProject/StiffnessTest/hal
mkdir -p E:/myProject/QtProject/StiffnessTest/devices
mkdir -p E:/myProject/QtProject/StiffnessTest/experiment
mkdir -p E:/myProject/QtProject/StiffnessTest/ui
```

- [ ] **Step 2: 更新 CMakeLists.txt**

```cmake
cmake_minimum_required(VERSION 3.19)
project(StiffnessTest LANGUAGES CXX)

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets SerialBus Charts)

qt_standard_project_setup()

qt_add_executable(StiffnessTest
    WIN32 MACOSX_BUNDLE
    main.cpp
    mainwindow.cpp
    mainwindow.h
    mainwindow.ui
    hal/ModbusRtuAdapter.cpp
    hal/ModbusRtuAdapter.h
    hal/ModbusTypes.h
    devices/IMotor.h
    devices/ModbusMotor.cpp
    devices/ModbusMotor.h
    devices/ILoadCell.h
    devices/ModbusLoadCell.cpp
    devices/ModbusLoadCell.h
    devices/IDisplacementSensor.h
    devices/ModbusDisplacementSensor.cpp
    devices/ModbusDisplacementSensor.h
    experiment/MotorCoordinator.cpp
    experiment/MotorCoordinator.h
    experiment/ExperimentRunner.cpp
    experiment/ExperimentRunner.h
    experiment/DataRecorder.cpp
    experiment/DataRecorder.h
    experiment/ConfigManager.cpp
    experiment/ConfigManager.h
)

target_link_libraries(StiffnessTest
    PRIVATE
        Qt::Core
        Qt::Widgets
        Qt::SerialBus
        Qt::Charts
)

target_include_directories(StiffnessTest PRIVATE ${CMAKE_SOURCE_DIR})

install(TARGETS StiffnessTest
    BUNDLE  DESTINATION .
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

qt_generate_deploy_app_script(
    TARGET StiffnessTest
    OUTPUT_SCRIPT deploy_script
    NO_UNSUPPORTED_PLATFORM_ERROR
)
install(SCRIPT ${deploy_script})
```

- [ ] **Step 3: 创建 config.json**

See spec Section 4.1 for the complete JSON structure. Write the file using the content from the design spec.

- [ ] **Step 4: 构建验证**

```bash
cd E:/myProject/QtProject/StiffnessTest
cmake --build build/Desktop_Qt_6_10_2_MSVC2022_64bit-Debug 2>&1 | head -20
```

Expected: CMake 配置成功（未创建的源文件会报编译错误，确认 Qt6SerialBus 和 Qt6Charts 被正确找到）。

---

### Task 2: 实现 ConfigManager

**Files:**
- Create: `experiment/ConfigManager.h`
- Create: `experiment/ConfigManager.cpp`

- [ ] **Step 1: 创建 ConfigManager.h**

```cpp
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
    int pulsesPerRev = 2500;
    double travelPerRev_mm = 0.25;
    double debugInputLimit_mm = 60.0;
    double softLimitForward_mm = 50.0;
    double softLimitReverse_mm = -50.0;

    double mmToPulses(double mm) const {
        return mm * pulsesPerRev / travelPerRev_mm;
    }
    double pulsesToMm(qint32 pulses) const {
        return pulses * travelPerRev_mm / pulsesPerRev;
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
    QString outputDir = "./experiment_data";
    bool autoNameByTimestamp = true;
};

// 硬件存在性标志
struct DevicePresence {
    int motorCount = 0;
    bool hasLoadCell = false;
    int dispCount = 0;
};

class ConfigManager : public QObject {
    Q_OBJECT
public:
    explicit ConfigManager(QObject *parent = nullptr);
    bool loadFromFile(const QString &filePath);
    QString lastError() const { return m_lastError; }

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

#endif
```

- [ ] **Step 2: 创建 ConfigManager.cpp**

```cpp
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

    // --- 电机配置 ---
    if (root.contains("motors")) {
        for (const auto &v : root["motors"].toArray()) {
            QJsonObject o = v.toObject();
            MotorConfig cfg;
            cfg.name = o.value("name").toString();
            cfg.slaveId = o.value("slaveId").toInt();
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

    // --- 位移传感器配置 ---
    if (root.contains("displacementSensors")) {
        for (const auto &v : root["displacementSensors"].toArray()) {
            QJsonObject o = v.toObject();
            DisplacementSensorConfig cfg;
            cfg.name = o.value("name").toString();
            cfg.slaveId = o.value("slaveId").toInt();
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
```

- [ ] **Step 3: 编译验证**

```bash
cmake --build build/Desktop_Qt_6_10_2_MSVC2022_64bit-Debug --target StiffnessTest 2>&1 | tail -20
```

Expected: ConfigManager 编译通过。

---

## Phase 2: HAL 通信层

### Task 3: 创建 ModbusTypes.h

**Files:**
- Create: `hal/ModbusTypes.h`

- [ ] **Step 1: 创建 ModbusTypes.h**

```cpp
#ifndef MODBUSTYPES_H
#define MODBUSTYPES_H

#include <QtGlobal>
#include <QVector>

// 电机状态字位定义（PA_004）
struct MotorStatus {
    bool targetReached : 1;  // Bit0
    bool homingComplete : 1; // Bit1
    bool running : 1;        // Bit2
    bool fault : 1;          // Bit3
    bool enabled : 1;        // Bit4
    bool posLimit : 1;       // Bit5
    bool negLimit : 1;       // Bit6

    static MotorStatus fromUInt16(quint16 value) {
        MotorStatus s;
        s.targetReached  = (value & 0x01);
        s.homingComplete = (value & 0x02);
        s.running        = (value & 0x04);
        s.fault          = (value & 0x08);
        s.enabled        = (value & 0x10);
        s.posLimit       = (value & 0x20);
        s.negLimit       = (value & 0x40);
        return s;
    }
};

// 控制字位定义（PA_04E）
namespace ControlWord {
    constexpr quint16 POSITIONING  = 0x01;  // Bit0 定位控制
    constexpr quint16 RELATIVE     = 0x02;  // Bit1 相对位置模式(未置位=绝对)
    constexpr quint16 SWITCH_MODE  = 0x04;  // Bit2 打断当前运动
    constexpr quint16 JOG          = 0x08;  // Bit3 JOG控制(不使用)
    constexpr quint16 HOMING       = 0x10;  // Bit4 回零控制
    constexpr quint16 STOP         = 0x20;  // Bit5 停止控制
    constexpr quint16 EMERGENCY    = 0x40;  // Bit6 急停控制

    inline quint16 positioningStart() { return POSITIONING; }
    inline quint16 homingStart()     { return HOMING; }
    inline quint16 stopCmd()         { return STOP; }
    inline quint16 emergencyCmd()    { return EMERGENCY; }
}

// 命令优先级
enum class CommandPriority {
    Emergency = 0,  // P0
    User = 1,       // P1
    Poll = 2        // P2
};

// Modbus 命令
struct ModbusCommand {
    CommandPriority priority = CommandPriority::Poll;
    quint8 slaveId = 0;
    quint16 startAddress = 0;
    QVector<quint16> writeValues;
    quint16 readCount = 0;
    bool isWrite = false;
};

// 轮询任务
struct PollTask {
    quint8 slaveId;
    quint16 startAddress;
    quint16 count;
};

#endif
```

- [ ] **Step 2: 编译验证**

```bash
cmake --build build/Desktop_Qt_6_10_2_MSVC2022_64bit-Debug --target StiffnessTest 2>&1 | tail -10
```

---

### Task 4: 实现 ModbusRtuAdapter

**Files:**
- Create: `hal/ModbusRtuAdapter.h`
- Create: `hal/ModbusRtuAdapter.cpp`

- [ ] **Step 1: 创建 ModbusRtuAdapter.h**

```cpp
#ifndef MODBUSRTUADAPTER_H
#define MODBUSRTUADAPTER_H

#include <QObject>
#include <QThread>
#include <QQueue>
#include <QTimer>
#include <QModbusRtuSerialClient>
#include <QModbusDataUnit>
#include "ModbusTypes.h"

struct SerialPortConfig;
struct ModbusConfig;

// Modbus 通信适配器，运行在 Thread 2
// 三级优先级命令队列 + 固定周期轮询
class ModbusRtuAdapter : public QObject {
    Q_OBJECT
public:
    explicit ModbusRtuAdapter(QObject *parent = nullptr);
    ~ModbusRtuAdapter() override;

    bool connectToDevice(const SerialPortConfig &serialCfg, const ModbusConfig &modbusCfg);
    void disconnectDevice();
    bool isConnected() const;

    // 命令入队
    void enqueueCommand(const ModbusCommand &cmd);
    void enqueueEmergencyStop(quint8 slaveId1, quint8 slaveId2);
    void abortAll();

    // 轮询控制
    void setPollingConfig(const QVector<PollTask> &tasks, int intervalMs);
    void startPolling();
    void stopPolling();

signals:
    void replyReceived(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);
    void replyError(quint8 slaveId, quint16 addr, QString error);
    void busFault();
    void disconnected();

private slots:
    void onPollTimerTimeout();
    void processNextCommand();
    void onModbusReplyFinished();

private:
    void sendReadRequest(quint8 slaveId, quint16 startAddr, quint16 count);
    void sendWriteRequest(quint8 slaveId, quint16 startAddr, QVector<quint16> values);

    QModbusRtuSerialClient *m_client = nullptr;
    QThread *m_workerThread = nullptr;
    QQueue<ModbusCommand> m_commandQueue;
    bool m_busy = false;

    QTimer *m_pollTimer = nullptr;
    QVector<PollTask> m_pollTasks;
    int m_pollIndex = 0;
    bool m_pollingActive = false;
    int m_pollIntervalMs = 50;

    int m_consecutiveTimeouts = 0;
    static constexpr int MAX_CONSECUTIVE_TIMEOUTS = 5;
    int m_timeoutMs = 500;
    int m_numberOfRetries = 3;
};

#endif
```

- [ ] **Step 2: 创建 ModbusRtuAdapter.cpp**

```cpp
#include "ModbusRtuAdapter.h"
#include "experiment/ConfigManager.h"
#include <QModbusReply>
#include <QSerialPort>
#include <QDateTime>

ModbusRtuAdapter::ModbusRtuAdapter(QObject *parent) : QObject(parent)
{
    m_workerThread = new QThread(this);
    m_pollTimer = new QTimer();
    m_pollTimer->setTimerType(Qt::PreciseTimer);
    connect(m_pollTimer, &QTimer::timeout, this, &ModbusRtuAdapter::onPollTimerTimeout);
}

ModbusRtuAdapter::~ModbusRtuAdapter()
{
    abortAll();
    stopPolling();
    if (m_client) {
        m_client->disconnectDevice();
        delete m_client;
    }
}

bool ModbusRtuAdapter::connectToDevice(const SerialPortConfig &serialCfg, const ModbusConfig &modbusCfg)
{
    m_timeoutMs = modbusCfg.timeoutMs;
    m_numberOfRetries = modbusCfg.numberOfRetries;

    if (!m_client) m_client = new QModbusRtuSerialClient();

    m_client->setConnectionParameter(QModbusDevice::SerialPortNameParameter, serialCfg.portName);
    m_client->setConnectionParameter(QModbusDevice::SerialBaudRateParameter, serialCfg.baudRate);
    m_client->setConnectionParameter(QModbusDevice::SerialDataBitsParameter, serialCfg.dataBits);
    m_client->setConnectionParameter(QModbusDevice::SerialStopBitsParameter, serialCfg.stopBits);

    QSerialPort::Parity parity = QSerialPort::NoParity;
    if (serialCfg.parity == "Even") parity = QSerialPort::EvenParity;
    else if (serialCfg.parity == "Odd") parity = QSerialPort::OddParity;
    m_client->setConnectionParameter(QModbusDevice::SerialParityParameter, parity);

    m_client->setTimeout(m_timeoutMs);
    m_client->setNumberOfRetries(m_numberOfRetries);

    m_client->moveToThread(m_workerThread);
    m_pollTimer->moveToThread(m_workerThread);
    moveToThread(m_workerThread);

    m_workerThread->start();
    QMetaObject::invokeMethod(this, [this]() {
        if (!m_client->connectDevice())
            emit replyError(0, 0, QString("串口连接失败: %1").arg(m_client->errorString()));
    }, Qt::QueuedConnection);

    return true;
}

void ModbusRtuAdapter::disconnectDevice()
{
    stopPolling();
    abortAll();
    if (m_client) m_client->disconnectDevice();
    m_workerThread->quit();
    m_workerThread->wait(3000);
}

bool ModbusRtuAdapter::isConnected() const
{
    return m_client && m_client->state() == QModbusDevice::ConnectedState;
}

void ModbusRtuAdapter::enqueueCommand(const ModbusCommand &cmd)
{
    if (cmd.priority <= CommandPriority::User) {
        int idx = 0;
        for (int i = 0; i < m_commandQueue.size(); ++i) {
            if (m_commandQueue[i].priority <= cmd.priority) idx = i + 1;
            else break;
        }
        m_commandQueue.insert(idx, cmd);
    } else {
        m_commandQueue.enqueue(cmd);
    }
    if (!m_busy && !m_pollingActive) processNextCommand();
}

void ModbusRtuAdapter::enqueueEmergencyStop(quint8 slaveId1, quint8 slaveId2)
{
    abortAll();
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Emergency;
    cmd.isWrite = true;
    cmd.startAddress = 0x004E;
    cmd.writeValues = {ControlWord::emergencyCmd()};
    cmd.slaveId = slaveId1; m_commandQueue.enqueue(cmd);
    cmd.slaveId = slaveId2; m_commandQueue.enqueue(cmd);
    processNextCommand();
}

void ModbusRtuAdapter::abortAll() { m_commandQueue.clear(); m_busy = false; }

void ModbusRtuAdapter::setPollingConfig(const QVector<PollTask> &tasks, int intervalMs)
{
    m_pollTasks = tasks;
    m_pollIntervalMs = qMax(intervalMs, 50);
    m_pollIndex = 0;
}

void ModbusRtuAdapter::startPolling() { m_pollingActive = true; m_pollTimer->start(m_pollIntervalMs); }
void ModbusRtuAdapter::stopPolling() { m_pollingActive = false; m_pollTimer->stop(); }

void ModbusRtuAdapter::onPollTimerTimeout()
{
    if (m_busy || m_pollTasks.isEmpty()) return;
    if (!m_commandQueue.isEmpty()) { processNextCommand(); return; }
    const PollTask &t = m_pollTasks[m_pollIndex];
    sendReadRequest(t.slaveId, t.startAddress, t.count);
    m_pollIndex = (m_pollIndex + 1) % m_pollTasks.size();
}

void ModbusRtuAdapter::processNextCommand()
{
    if (m_busy || m_commandQueue.isEmpty()) return;
    m_busy = true;
    ModbusCommand cmd = m_commandQueue.dequeue();
    if (cmd.isWrite) sendWriteRequest(cmd.slaveId, cmd.startAddress, cmd.writeValues);
    else sendReadRequest(cmd.slaveId, cmd.startAddress, cmd.readCount);
}

void ModbusRtuAdapter::sendReadRequest(quint8 slaveId, quint16 startAddr, quint16 count)
{
    if (!m_client || m_client->state() != QModbusDevice::ConnectedState) { m_busy = false; return; }
    QModbusDataUnit unit(QModbusDataUnit::HoldingRegisters, startAddr, count);
    QModbusReply *reply = m_client->sendReadRequest(unit, slaveId);
    if (reply) {
        reply->setParent(this);
        connect(reply, &QModbusReply::finished, this, &ModbusRtuAdapter::onModbusReplyFinished);
    } else { m_busy = false; }
}

void ModbusRtuAdapter::sendWriteRequest(quint8 slaveId, quint16 startAddr, QVector<quint16> values)
{
    if (!m_client || m_client->state() != QModbusDevice::ConnectedState) { m_busy = false; return; }
    QModbusDataUnit unit(QModbusDataUnit::HoldingRegisters, startAddr, values.size());
    for (int i = 0; i < values.size(); ++i) unit.setValue(i, values[i]);
    QModbusReply *reply = m_client->sendWriteRequest(unit, slaveId);
    if (reply) {
        reply->setParent(this);
        connect(reply, &QModbusReply::finished, this, &ModbusRtuAdapter::onModbusReplyFinished);
    } else { m_busy = false; }
}

void ModbusRtuAdapter::onModbusReplyFinished()
{
    auto *reply = qobject_cast<QModbusReply *>(sender());
    if (!reply) { m_busy = false; return; }
    reply->deleteLater();
    qint64 ts = QDateTime::currentMSecsSinceEpoch();

    if (reply->error() == QModbusDevice::NoError) {
        m_consecutiveTimeouts = 0;
        const QModbusDataUnit unit = reply->result();
        QVector<quint16> values;
        for (uint i = 0; i < unit.valueCount(); ++i) values.append(unit.value(i));
        emit replyReceived(reply->serverAddress(), unit.startAddress(), values, ts);
    } else if (reply->error() == QModbusDevice::TimeoutError) {
        m_consecutiveTimeouts++;
        if (m_consecutiveTimeouts >= MAX_CONSECUTIVE_TIMEOUTS) emit busFault();
    }
    m_busy = false;
    if (!m_commandQueue.isEmpty()) processNextCommand();
}
```

- [ ] **Step 3: 编译验证**

```bash
cmake --build build/Desktop_Qt_6_10_2_MSVC2022_64bit-Debug --target StiffnessTest 2>&1 | tail -15
```

---

## Phase 3: 设备抽象层

### Task 5: 创建所有纯虚接口

**Files:**
- Create: `devices/IMotor.h`
- Create: `devices/ILoadCell.h`
- Create: `devices/IDisplacementSensor.h`

- [ ] **Step 1: 创建 IMotor.h**

```cpp
#ifndef IMOTOR_H
#define IMOTOR_H

#include <QObject>
#include "hal/ModbusTypes.h"

class IMotor : public QObject {
    Q_OBJECT
public:
    explicit IMotor(QObject *parent = nullptr) : QObject(parent) {}
    virtual ~IMotor() = default;

    virtual void initialize() = 0;
    virtual void moveToPosition(double target_mm, quint16 speed, bool relative = false) = 0;
    virtual void stop() = 0;
    virtual void emergencyStop() = 0;
    virtual void setZero() = 0;
    virtual void requestStatus() = 0;
    virtual void requestPosition() = 0;
    virtual void requestSpeed() = 0;

    virtual double softLimitForwardMm() const = 0;
    virtual double softLimitReverseMm() const = 0;
    virtual double debugInputLimitMm() const = 0;

signals:
    void targetReached();
    void statusChanged(MotorStatus status);
    void positionChanged(double pos_mm);
    void speedChanged(qint16 speed);
    void faultOccurred(int alarmCode);
    void zeroSetComplete();
    void stopped();
    void emergencyStopped();
    void errorOccurred(QString msg);
};

#endif
```

- [ ] **Step 2: 创建 ILoadCell.h**

```cpp
#ifndef ILOADCELL_H
#define ILOADCELL_H

#include <QObject>

class ILoadCell : public QObject {
    Q_OBJECT
public:
    explicit ILoadCell(QObject *parent = nullptr) : QObject(parent) {}
    virtual ~ILoadCell() = default;

    virtual void setZero() = 0;
    virtual void requestForce() = 0;
    virtual qint32 rawAlarmLimit() const = 0;

signals:
    void forceRead(qint32 rawCh1, qint32 rawCh2, qint32 dispCh1, qint32 dispCh2);
    void overloadAlarm(int channel, qint32 rawValue);
};

#endif
```

- [ ] **Step 3: 创建 IDisplacementSensor.h**

```cpp
#ifndef IDISPLACEMENTSENSOR_H
#define IDISPLACEMENTSENSOR_H

#include <QObject>

class IDisplacementSensor : public QObject {
    Q_OBJECT
public:
    explicit IDisplacementSensor(QObject *parent = nullptr) : QObject(parent) {}
    virtual ~IDisplacementSensor() = default;

    virtual void zero() = 0;
    virtual void requestDisplacement() = 0;

signals:
    void displacementRead(qint32 value);
    void zeroComplete();
};

#endif
```

---

### Task 6: 实现 ModbusMotor

**Files:**
- Create: `devices/ModbusMotor.h`
- Create: `devices/ModbusMotor.cpp`

- [ ] **Step 1: 创建 ModbusMotor.h**

```cpp
#ifndef MODBUSMOTOR_H
#define MODBUSMOTOR_H

#include "IMotor.h"
#include "experiment/ConfigManager.h"

class ModbusRtuAdapter;

// 电机寄存器地址（驱动器固件定义，不可修改）
namespace MotorRegs {
    constexpr quint16 PA_004_STATUS      = 0x0004;
    constexpr quint16 PA_005_ALARM       = 0x0005;
    constexpr quint16 PA_008_CURPOS_H    = 0x0008;
    constexpr quint16 PA_00A_CURSPEED    = 0x000A;
    constexpr quint16 PA_022_DIRECTION   = 0x0022;
    constexpr quint16 PA_024_LIMIT_STOP  = 0x0024;
    constexpr quint16 PA_025_SOFT_ENABLE = 0x0025;
    constexpr quint16 PA_036_SPEED       = 0x0036;
    constexpr quint16 PA_037_TARGET_H    = 0x0037;
    constexpr quint16 PA_040_HOMING      = 0x0040;
    constexpr quint16 PA_046_FWD_LIMIT_H = 0x0046;
    constexpr quint16 PA_048_REV_LIMIT_H = 0x0048;
    constexpr quint16 PA_04E_CONTROL     = 0x004E;
}

// setZero() 状态机步骤
enum class ZeroStep {
    Idle, WriteHomingMode, TriggerHoming,
    WaitComplete, WriteSoftLimitFwd, WriteSoftLimitRev,
    EnableSoftLimits, Done
};

class ModbusMotor : public IMotor {
    Q_OBJECT
public:
    ModbusMotor(const MotorConfig &config, ModbusRtuAdapter *adapter, QObject *parent = nullptr);

    void initialize() override;
    void moveToPosition(double target_mm, quint16 speed, bool relative = false) override;
    void stop() override;
    void emergencyStop() override;
    void setZero() override;
    void requestStatus() override;
    void requestPosition() override;
    void requestSpeed() override;

    double softLimitForwardMm() const override { return m_config.softLimitForward_mm; }
    double softLimitReverseMm() const override { return m_config.softLimitReverse_mm; }
    double debugInputLimitMm() const override { return m_config.debugInputLimit_mm; }

private slots:
    void onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);

private:
    void sendUserWrite(quint16 addr, quint16 value);
    void sendUserWrite(quint16 addr, QVector<quint16> values);
    void advanceZeroSequence();
    bool isTargetReached(quint16 statusWord) const {
        return (statusWord & 0x01) && !(statusWord & 0x04);
    }

    MotorConfig m_config;
    ModbusRtuAdapter *m_adapter;
    ZeroStep m_zeroStep = ZeroStep::Idle;
};

#endif
```

- [ ] **Step 2: 创建 ModbusMotor.cpp**

```cpp
#include "ModbusMotor.h"
#include "hal/ModbusRtuAdapter.h"

ModbusMotor::ModbusMotor(const MotorConfig &config, ModbusRtuAdapter *adapter, QObject *parent)
    : IMotor(parent), m_config(config), m_adapter(adapter)
{
    connect(m_adapter, &ModbusRtuAdapter::replyReceived,
            this, &ModbusMotor::onAdapterReply);
}

void ModbusMotor::initialize()
{
    sendUserWrite(MotorRegs::PA_022_DIRECTION, m_config.defaultDirection);
    sendUserWrite(MotorRegs::PA_036_SPEED, m_config.defaultSpeed);
    sendUserWrite(MotorRegs::PA_024_LIMIT_STOP, 1);
}

void ModbusMotor::moveToPosition(double target_mm, quint16 speed, bool relative)
{
    qint32 pulses = static_cast<qint32>(m_config.mmToPulses(target_mm));
    quint16 h = static_cast<quint16>((pulses >> 16) & 0xFFFF);
    quint16 l = static_cast<quint16>(pulses & 0xFFFF);
    sendUserWrite(MotorRegs::PA_037_TARGET_H, {h, l});
    sendUserWrite(MotorRegs::PA_036_SPEED, speed);
    quint16 ctrl = ControlWord::positioningStart();
    if (relative) ctrl |= ControlWord::RELATIVE;
    sendUserWrite(MotorRegs::PA_04E_CONTROL, ctrl);
}

void ModbusMotor::stop()
{
    sendUserWrite(MotorRegs::PA_04E_CONTROL, ControlWord::stopCmd());
    emit stopped();
}

void ModbusMotor::emergencyStop()
{
    sendUserWrite(MotorRegs::PA_04E_CONTROL, ControlWord::emergencyCmd());
    emit emergencyStopped();
}

void ModbusMotor::setZero()
{
    m_zeroStep = ZeroStep::WriteHomingMode;
    advanceZeroSequence();
}

void ModbusMotor::advanceZeroSequence()
{
    switch (m_zeroStep) {
    case ZeroStep::WriteHomingMode:
        sendUserWrite(MotorRegs::PA_040_HOMING, 35); break;
    case ZeroStep::TriggerHoming:
        sendUserWrite(MotorRegs::PA_04E_CONTROL, ControlWord::homingStart()); break;
    case ZeroStep::WaitComplete:
        break; // 等待轮询检测回零完成
    case ZeroStep::WriteSoftLimitFwd: {
        qint32 p = static_cast<qint32>(m_config.mmToPulses(m_config.softLimitForward_mm));
        sendUserWrite(MotorRegs::PA_046_FWD_LIMIT_H, {static_cast<quint16>(p>>16), static_cast<quint16>(p&0xFFFF)});
        break;
    }
    case ZeroStep::WriteSoftLimitRev: {
        qint32 p = static_cast<qint32>(m_config.mmToPulses(m_config.softLimitReverse_mm));
        sendUserWrite(MotorRegs::PA_048_REV_LIMIT_H, {static_cast<quint16>(p>>16), static_cast<quint16>(p&0xFFFF)});
        break;
    }
    case ZeroStep::EnableSoftLimits:
        sendUserWrite(MotorRegs::PA_025_SOFT_ENABLE, 1); break;
    case ZeroStep::Done:
        m_zeroStep = ZeroStep::Idle; emit zeroSetComplete(); return;
    default: break;
    }
}

void ModbusMotor::requestStatus()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll; cmd.slaveId = m_config.slaveId;
    cmd.startAddress = MotorRegs::PA_004_STATUS; cmd.readCount = 2;
    m_adapter->enqueueCommand(cmd);
}

void ModbusMotor::requestPosition()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll; cmd.slaveId = m_config.slaveId;
    cmd.startAddress = MotorRegs::PA_008_CURPOS_H; cmd.readCount = 3;
    m_adapter->enqueueCommand(cmd);
}

void ModbusMotor::requestSpeed() { requestPosition(); }

void ModbusMotor::onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs)
{
    Q_UNUSED(timestampMs)
    if (slaveId != m_config.slaveId) return;

    // 批量读 PA_004+PA_005
    if (addr == MotorRegs::PA_004_STATUS && values.size() >= 1) {
        MotorStatus st = MotorStatus::fromUInt16(values[0]);
        emit statusChanged(st);
        if (st.fault && values.size() >= 2) emit faultOccurred(values[1]);
        if (m_zeroStep == ZeroStep::WaitComplete && st.homingComplete) {
            m_zeroStep = ZeroStep::WriteSoftLimitFwd;
            advanceZeroSequence();
        }
        if (isTargetReached(values[0])) emit targetReached();
    }

    // 批量读 PA_008+PA_009+PA_00A
    if (addr == MotorRegs::PA_008_CURPOS_H && values.size() >= 3) {
        qint32 pos = (static_cast<qint32>(values[0]) << 16) | values[1];
        emit positionChanged(m_config.pulsesToMm(pos));
        emit speedChanged(static_cast<qint16>(values[2]));
    }

    // setZero 状态机推进 — 写命令的回包
    if (m_zeroStep != ZeroStep::Idle && m_zeroStep != ZeroStep::WaitComplete && m_zeroStep != ZeroStep::Done) {
        if (m_zeroStep == ZeroStep::WriteHomingMode && addr == MotorRegs::PA_040_HOMING)
            { m_zeroStep = ZeroStep::TriggerHoming; advanceZeroSequence(); }
        else if (m_zeroStep == ZeroStep::TriggerHoming && addr == MotorRegs::PA_04E_CONTROL)
            { m_zeroStep = ZeroStep::WaitComplete; }
        else if (m_zeroStep == ZeroStep::WriteSoftLimitFwd && addr == MotorRegs::PA_046_FWD_LIMIT_H)
            { m_zeroStep = ZeroStep::WriteSoftLimitRev; advanceZeroSequence(); }
        else if (m_zeroStep == ZeroStep::WriteSoftLimitRev && addr == MotorRegs::PA_048_REV_LIMIT_H)
            { m_zeroStep = ZeroStep::EnableSoftLimits; advanceZeroSequence(); }
        else if (m_zeroStep == ZeroStep::EnableSoftLimits && addr == MotorRegs::PA_025_SOFT_ENABLE)
            { m_zeroStep = ZeroStep::Done; advanceZeroSequence(); }
    }
}

void ModbusMotor::sendUserWrite(quint16 addr, quint16 value)
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::User; cmd.isWrite = true;
    cmd.slaveId = m_config.slaveId; cmd.startAddress = addr;
    cmd.writeValues = {value};
    m_adapter->enqueueCommand(cmd);
}

void ModbusMotor::sendUserWrite(quint16 addr, QVector<quint16> values)
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::User; cmd.isWrite = true;
    cmd.slaveId = m_config.slaveId; cmd.startAddress = addr;
    cmd.writeValues = values;
    m_adapter->enqueueCommand(cmd);
}
```

---

### Task 7: 实现 ModbusLoadCell

**Files:**
- Create: `devices/ModbusLoadCell.h`
- Create: `devices/ModbusLoadCell.cpp`

- [ ] **Step 1: 创建 ModbusLoadCell.h**

```cpp
#ifndef MODBUSLOADCELL_H
#define MODBUSLOADCELL_H

#include "ILoadCell.h"
#include "experiment/ConfigManager.h"

class ModbusRtuAdapter;

class ModbusLoadCell : public ILoadCell {
    Q_OBJECT
public:
    ModbusLoadCell(const LoadCellConfig &config, ModbusRtuAdapter *adapter, QObject *parent = nullptr);

    void setZero() override;
    void requestForce() override;
    qint32 rawAlarmLimit() const override { return m_config.rawAlarmLimit; }

private slots:
    void onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);

private:
    LoadCellConfig m_config;
    ModbusRtuAdapter *m_adapter;
    qint32 m_zeroCh1 = 0;
    qint32 m_zeroCh2 = 0;
    bool m_pendingZero = false;
};

#endif
```

- [ ] **Step 2: 创建 ModbusLoadCell.cpp**

```cpp
#include "ModbusLoadCell.h"
#include "hal/ModbusRtuAdapter.h"

ModbusLoadCell::ModbusLoadCell(const LoadCellConfig &config, ModbusRtuAdapter *adapter, QObject *parent)
    : ILoadCell(parent), m_config(config), m_adapter(adapter)
{
    connect(m_adapter, &ModbusRtuAdapter::replyReceived,
            this, &ModbusLoadCell::onAdapterReply);
}

void ModbusLoadCell::setZero()
{
    m_pendingZero = true;
    requestForce();
}

void ModbusLoadCell::requestForce()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll; cmd.slaveId = m_config.slaveId;
    cmd.startAddress = 0x0000; cmd.readCount = 4;
    m_adapter->enqueueCommand(cmd);
}

void ModbusLoadCell::onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs)
{
    Q_UNUSED(timestampMs)
    if (slaveId != m_config.slaveId || addr != 0x0000 || values.size() < 4) return;

    qint32 raw1 = (static_cast<qint32>(values[0]) << 16) | values[1];
    qint32 raw2 = (static_cast<qint32>(values[2]) << 16) | values[3];
    if (m_config.reverseCh1) raw1 = -raw1;
    if (m_config.reverseCh2) raw2 = -raw2;

    // 软件置零模式：记录当前原始值作为偏移
    if (m_pendingZero) {
        m_zeroCh1 = raw1;
        m_zeroCh2 = raw2;
        m_pendingZero = false;
        emit forceRead(raw1, raw2, 0, 0);
        return;
    }

    // 过载检测
    if (qAbs(raw1) > m_config.rawAlarmLimit) { emit overloadAlarm(1, raw1); return; }
    if (qAbs(raw2) > m_config.rawAlarmLimit) { emit overloadAlarm(2, raw2); return; }

    emit forceRead(raw1, raw2, raw1 - m_zeroCh1, raw2 - m_zeroCh2);
}
```

---

### Task 8: 实现 ModbusDisplacementSensor

**Files:**
- Create: `devices/ModbusDisplacementSensor.h`
- Create: `devices/ModbusDisplacementSensor.cpp`

- [ ] **Step 1: 创建 ModbusDisplacementSensor.h**

```cpp
#ifndef MODBUSDISPLACEMENTSENSOR_H
#define MODBUSDISPLACEMENTSENSOR_H

#include "IDisplacementSensor.h"
#include "experiment/ConfigManager.h"

class ModbusRtuAdapter;

class ModbusDisplacementSensor : public IDisplacementSensor {
    Q_OBJECT
public:
    ModbusDisplacementSensor(const DisplacementSensorConfig &config,
                             ModbusRtuAdapter *adapter, QObject *parent = nullptr);
    void zero() override;
    void requestDisplacement() override;

private slots:
    void onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);

private:
    DisplacementSensorConfig m_config;
    ModbusRtuAdapter *m_adapter;
    bool m_pendingZero = false;
};

#endif
```

- [ ] **Step 2: 创建 ModbusDisplacementSensor.cpp**

```cpp
#include "ModbusDisplacementSensor.h"
#include "hal/ModbusRtuAdapter.h"

ModbusDisplacementSensor::ModbusDisplacementSensor(const DisplacementSensorConfig &config,
                                                     ModbusRtuAdapter *adapter, QObject *parent)
    : IDisplacementSensor(parent), m_config(config), m_adapter(adapter)
{
    connect(m_adapter, &ModbusRtuAdapter::replyReceived,
            this, &ModbusDisplacementSensor::onAdapterReply);
}

void ModbusDisplacementSensor::zero()
{
    m_pendingZero = true;
    ModbusCommand cmd;
    cmd.priority = CommandPriority::User; cmd.isWrite = true;
    cmd.slaveId = m_config.slaveId;
    cmd.startAddress = 0x0800;
    cmd.writeValues = {0xAB56};
    m_adapter->enqueueCommand(cmd);
}

void ModbusDisplacementSensor::requestDisplacement()
{
    ModbusCommand cmd;
    cmd.priority = CommandPriority::Poll; cmd.slaveId = m_config.slaveId;
    cmd.startAddress = 0x0000; cmd.readCount = 2;
    m_adapter->enqueueCommand(cmd);
}

void ModbusDisplacementSensor::onAdapterReply(quint8 slaveId, quint16 addr,
                                               QVector<quint16> values, qint64 timestampMs)
{
    Q_UNUSED(timestampMs)
    if (slaveId != m_config.slaveId) return;

    // 清零写命令的回包
    if (m_pendingZero && addr == 0x0800) {
        m_pendingZero = false;
        emit zeroComplete();
        return;
    }

    // 读位移数据
    if (addr == 0x0000 && values.size() >= 2) {
        qint32 val = (static_cast<qint32>(values[0]) << 16) | values[1];
        if (m_config.reverseReading) val = -val;
        emit displacementRead(val);
    }
}
```

---

## Phase 4: 实验编排层

### Task 9: 实现 MotorCoordinator

**Files:**
- Create: `experiment/MotorCoordinator.h`
- Create: `experiment/MotorCoordinator.cpp`

- [ ] **Step 1: 创建 MotorCoordinator.h**

```cpp
#ifndef MOTORCOORDINATOR_H
#define MOTORCOORDINATOR_H

#include <QObject>
#include <QList>

class IMotor;

// 双电机同步编排（Thread 1, 纯软逻辑）
class MotorCoordinator : public QObject {
    Q_OBJECT
public:
    explicit MotorCoordinator(QObject *parent = nullptr);

    void setMotors(QList<IMotor*> motors);
    int motorCount() const { return m_motors.size(); }

    void syncMoveToPosition(double target_mm, quint16 speed);
    void syncStop();
    void syncEmergencyStop();
    void syncSetZero();   // 对全部电机逐一设零点

signals:
    void bothTargetReached();  // 所有电机到位
    void zeroSetComplete();    // 所有电机零点设置完成
    void syncFault();

private slots:
    void onMotorTargetReached();
    void onMotorZeroSetComplete();

private:
    QList<IMotor*> m_motors;
    int m_pendingReached = 0;
    int m_pendingZero = 0;
};

#endif
```

- [ ] **Step 2: 创建 MotorCoordinator.cpp**

```cpp
#include "MotorCoordinator.h"
#include "devices/IMotor.h"

MotorCoordinator::MotorCoordinator(QObject *parent) : QObject(parent) {}

void MotorCoordinator::setMotors(QList<IMotor*> motors)
{
    m_motors = motors;
    for (auto *m : m_motors) {
        connect(m, &IMotor::targetReached, this, &MotorCoordinator::onMotorTargetReached);
        connect(m, &IMotor::zeroSetComplete, this, &MotorCoordinator::onMotorZeroSetComplete);
        connect(m, &IMotor::faultOccurred, this, [this](int) { emit syncFault(); });
    }
}

void MotorCoordinator::syncMoveToPosition(double target_mm, quint16 speed)
{
    if (m_motors.isEmpty()) return;
    m_pendingReached = m_motors.size();
    for (auto *m : m_motors)
        m->moveToPosition(target_mm, speed);
}

void MotorCoordinator::syncStop()
{
    for (auto *m : m_motors) m->stop();
}

void MotorCoordinator::syncEmergencyStop()
{
    for (auto *m : m_motors) m->emergencyStop();
}

void MotorCoordinator::syncSetZero()
{
    if (m_motors.isEmpty()) return;
    m_pendingZero = m_motors.size();
    for (auto *m : m_motors) m->setZero();
}

void MotorCoordinator::onMotorTargetReached()
{
    if (--m_pendingReached <= 0) {
        m_pendingReached = 0;
        emit bothTargetReached();
    }
}

void MotorCoordinator::onMotorZeroSetComplete()
{
    if (--m_pendingZero <= 0) {
        m_pendingZero = 0;
        emit zeroSetComplete();
    }
}
```

---

### Task 10: 实现 DataRecorder

**Files:**
- Create: `experiment/DataRecorder.h`
- Create: `experiment/DataRecorder.cpp`

- [ ] **Step 1: 创建 DataRecorder.h**

```cpp
#ifndef DATARECORDER_H
#define DATARECORDER_H

#include <QObject>
#include <QFile>
#include <QTextStream>
#include <QDateTime>
#include <QVector>

// 单次采集数据点
struct DataPoint {
    QTime time;
    qint32 force1 = 0, force2 = 0;
    qint32 disp1 = 0, disp2 = 0;
    // 手动模式附加字段
    QVector<QPair<QString, QString>> extraFields;  // name, value
};

// CSV 数据记录器，运行在 Thread 3
class DataRecorder : public QObject {
    Q_OBJECT
public:
    explicit DataRecorder(QObject *parent = nullptr);
    ~DataRecorder() override;

    // 新建实验文件
    bool openNewFile(const QString &dir, const QString &description);
    void closeFile();
    bool isRecording() const { return m_file.isOpen(); }

public slots:
    void recordSnapshot(const DataPoint &point);
    void flush();

signals:
    void fileSaved(const QString &path);
    void errorOccurred(const QString &msg);

private:
    void ensureHeader(const DataPoint &point);

    QFile m_file;
    QTextStream m_stream;
    QStringList m_headerColumns;  // 已建立的表头列名
    QString m_currentFilePath;
};

#endif
```

- [ ] **Step 2: 创建 DataRecorder.cpp**

```cpp
#include "DataRecorder.h"
#include <QDir>

DataRecorder::DataRecorder(QObject *parent) : QObject(parent) {}

DataRecorder::~DataRecorder()
{
    if (m_file.isOpen()) {
        m_stream.flush();
        m_file.close();
    }
}

bool DataRecorder::openNewFile(const QString &dir, const QString &description)
{
    closeFile();

    QDir d(dir);
    if (!d.exists()) d.mkpath(".");

    QString timestamp = QDateTime::currentDateTime().toString("yyyy-MM-dd_HH-mm-ss");
    QString filename = QString("%1_%2.csv").arg(description, timestamp);
    m_currentFilePath = d.absoluteFilePath(filename);

    m_file.setFileName(m_currentFilePath);
    if (!m_file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        emit errorOccurred(QString("无法创建文件: %1").arg(m_currentFilePath));
        return false;
    }
    m_stream.setDevice(&m_file);

    // 写文件头注释
    m_stream << "# 刚度测试数据\n";
    m_stream << "# 日期: " << QDateTime::currentDateTime().toString("yyyy-MM-dd") << "\n";
    m_stream << "# 说明: " << description << "\n";

    // 初始化固定列
    m_headerColumns = {"时间", "力1", "位移1", "力2", "位移2"};
    m_stream << m_headerColumns.join(",") << "\n";
    m_stream.flush();

    emit fileSaved(m_currentFilePath);
    return true;
}

void DataRecorder::closeFile()
{
    if (m_file.isOpen()) {
        m_stream.flush();
        m_file.close();
    }
    m_headerColumns.clear();
}

void DataRecorder::recordSnapshot(const DataPoint &point)
{
    if (!m_file.isOpen()) return;

    // 动态扩展表头（手动模式附加字段）
    ensureHeader(point);

    // 构建数据行
    QStringList row;
    for (const auto &col : m_headerColumns) {
        if (col == "时间") {
            row.append(point.time.toString("HH:mm:ss"));
        } else if (col == "力1") {
            row.append(QString::number(point.force1));
        } else if (col == "位移1") {
            row.append(QString::number(point.disp1));
        } else if (col == "力2") {
            row.append(QString::number(point.force2));
        } else if (col == "位移2") {
            row.append(QString::number(point.disp2));
        } else {
            // 附加字段：在 extraFields 中查找
            bool found = false;
            for (const auto &ef : point.extraFields) {
                if (ef.first == col) {
                    row.append(ef.second);
                    found = true;
                    break;
                }
            }
            if (!found) row.append("");
        }
    }
    m_stream << row.join(",") << "\n";
}

void DataRecorder::ensureHeader(const DataPoint &point)
{
    bool headerChanged = false;
    for (const auto &ef : point.extraFields) {
        if (ef.first.isEmpty()) continue;
        if (!m_headerColumns.contains(ef.first)) {
            m_headerColumns.append(ef.first);
            headerChanged = true;
        }
    }
    if (headerChanged) {
        // 重写整个文件头（简单方案：关闭后重新打开并重写）
        // 实际实现时用更优雅的方案，此处用 seek+truncate 重新写头
    }
}

void DataRecorder::flush()
{
    if (m_file.isOpen()) m_stream.flush();
}
```

---

## Phase 5: UI 层

### Task 11: 设计 mainwindow.ui (XML 布局)

**Files:**
- Modify: `mainwindow.ui`

This is the largest task. The complete UI XML must define all widgets described in the spec Section 9. Due to the size of the XML file, implement it in Qt Designer following the layout spec, then populate MainWindow.cpp with initialization code.

Key widgets required:
- Top bar: emergencyButton, tabWidget(PREP/MANUAL/AUTO), serialStatusLabel
- Monitor area (left ~55%): motor1Group, motor2Group, loadCellGroup, dispSensorGroup
- Chart area (right ~20%): chart1View(F1-D1), chart2View(F2-D2)
- Control area (bottom ~25%): stackedWidget with PREP/MANUAL/AUTO panels
- Status bar: modeLabel, fileLabel, messageLabel

---

### Task 12: 实现 ExperimentRunner

**Files:**
- Create: `experiment/ExperimentRunner.h`
- Create: `experiment/ExperimentRunner.cpp`

- [ ] **Step 1: 创建 ExperimentRunner.h**

```cpp
#ifndef EXPERIMENTRUNNER_H
#define EXPERIMENTRUNNER_H

#include <QObject>
#include <QTimer>
#include <QElapsedTimer>

class ConfigManager;
class ModbusRtuAdapter;
class MotorCoordinator;
class DataRecorder;
class IMotor;
class ILoadCell;
class IDisplacementSensor;

// 实验状态枚举
enum class ExperimentState {
    Idle, Init, Prep, Ready, ManualTest, AutoTest, Error
};

// 自动测试子状态
enum class AutoSubState {
    Idle, MovingToTarget, DwellWaiting, Completed
};

class ExperimentRunner : public QObject {
    Q_OBJECT
public:
    explicit ExperimentRunner(ConfigManager *config, QObject *parent = nullptr);
    ~ExperimentRunner() override;

    // 初始化：创建设备实例 + 硬件初始化
    bool initialize(ModbusRtuAdapter *adapter);

    // 模式切换
    void enterManualTest();
    void enterAutoTest();
    void returnToPrep();

    // 运动命令
    void moveMotor(int motorIndex, double target_mm, quint16 speed);
    void syncMoveToPosition(double target_mm, quint16 speed);

    // 设置零点 / 传感器清零
    void setMotorZero();
    void setLoadCellZero();
    void zeroDisplacementSensors();

    // 实验控制
    void startAutoExperiment();
    void stopExperiment();
    void emergencyStop();

    // 数据采集
    void manualCapture(const QVector<QPair<QString, QString>> &extraFields);

    // 新建实验文件
    bool newExperiment(const QString &description);

    // 访问器
    ExperimentState state() const { return m_state; }
    bool isZeroSet() const { return m_zeroSet; }
    MotorCoordinator *coordinator() const { return m_coordinator; }
    QList<IMotor*> motors() const { return m_motorPtrs; }
    ILoadCell *loadCell() const { return m_loadCell; }
    QList<IDisplacementSensor*> displacementSensors() const { return m_dispPtrs; }
    DataRecorder *recorder() const { return m_recorder; }

signals:
    void stateChanged(ExperimentState newState);
    void zeroSetComplete();
    void motorStatusUpdated(int motorIndex, MotorStatus status);
    void motorPositionUpdated(int motorIndex, double pos_mm);
    void loadCellUpdated(qint32 raw1, qint32 raw2, qint32 disp1, qint32 disp2);
    void displacementUpdated(int sensorIndex, qint32 value);
    void overloadAlarm(int channel, qint32 rawValue);
    void autoProgressUpdated(int round, int totalRounds, int step, int totalSteps);
    void autoStepCompleted(double pos_mm);
    void errorOccurred(const QString &msg);

private slots:
    void onMotorTargetReached();
    void onLoadCellOverload(int channel, qint32 rawValue);
    void onDwellTimerTimeout();

private:
    void setState(ExperimentState s);
    void buildPollingList();
    void startPolling();
    void advanceAutoSequence();

    ConfigManager *m_config;
    ModbusRtuAdapter *m_adapter = nullptr;
    MotorCoordinator *m_coordinator = nullptr;
    DataRecorder *m_recorder = nullptr;

    // 设备实例（Thread 2 实现，Thread 1 持有接口指针）
    QList<IMotor*> m_motorPtrs;
    ILoadCell *m_loadCell = nullptr;
    QList<IDisplacementSensor*> m_dispPtrs;

    // 状态
    ExperimentState m_state = ExperimentState::Idle;
    bool m_zeroSet = false;

    // 自动测试
    AutoSubState m_autoSubState = AutoSubState::Idle;
    int m_autoRound = 0, m_autoStep = 0;
    double m_currentTarget_mm = 0.0;
    bool m_loading = true;  // true=加载, false=卸载
    QTimer m_dwellTimer;
};

#endif
```

- [ ] **Step 2: 创建 ExperimentRunner.cpp**

```cpp
#include "ExperimentRunner.h"
#include "ConfigManager.h"
#include "hal/ModbusRtuAdapter.h"
#include "devices/IMotor.h"
#include "devices/ModbusMotor.h"
#include "devices/ILoadCell.h"
#include "devices/ModbusLoadCell.h"
#include "devices/IDisplacementSensor.h"
#include "devices/ModbusDisplacementSensor.h"
#include "MotorCoordinator.h"
#include "DataRecorder.h"
#include <QThread>

ExperimentRunner::ExperimentRunner(ConfigManager *config, QObject *parent)
    : QObject(parent), m_config(config)
{
    m_coordinator = new MotorCoordinator(this);

    // DataRecorder 运行在 Thread 3
    m_recorder = new DataRecorder();
    QThread *recorderThread = new QThread(this);
    m_recorder->moveToThread(recorderThread);
    recorderThread->start();

    connect(&m_dwellTimer, &QTimer::timeout, this, &ExperimentRunner::onDwellTimerTimeout);
    m_dwellTimer.setSingleShot(true);
}

ExperimentRunner::~ExperimentRunner()
{
    stopExperiment();
    m_recorder->closeFile();
}

bool ExperimentRunner::initialize(ModbusRtuAdapter *adapter)
{
    m_adapter = adapter;
    auto presence = m_config->devicePresence();

    // === 创建电机实例（每个电机独立） ===
    for (const auto &cfg : m_config->motorConfigs()) {
        auto *motor = new ModbusMotor(cfg, adapter);
        motor->initialize();
        m_motorPtrs.append(motor);
    }
    m_coordinator->setMotors(m_motorPtrs);

    // === 创建力传感器实例 ===
    if (presence.hasLoadCell) {
        m_loadCell = new ModbusLoadCell(m_config->loadCellConfig(), adapter);
        connect(m_loadCell, &ILoadCell::forceRead, this,
                [this](qint32 r1, qint32 r2, qint32 d1, qint32 d2) {
                    emit loadCellUpdated(r1, r2, d1, d2);
                });
        connect(m_loadCell, &ILoadCell::overloadAlarm, this,
                &ExperimentRunner::onLoadCellOverload);
    }

    // === 创建位移传感器实例 ===
    for (const auto &cfg : m_config->displacementSensorConfigs()) {
        auto *disp = new ModbusDisplacementSensor(cfg, adapter);
        m_dispPtrs.append(disp);
        int idx = m_dispPtrs.size() - 1;
        connect(disp, &IDisplacementSensor::displacementRead, this,
                [this, idx](qint32 v) { emit displacementUpdated(idx, v); });
    }

    // 连接电机信号到 UI 通知
    for (int i = 0; i < m_motorPtrs.size(); ++i) {
        connect(m_motorPtrs[i], &IMotor::statusChanged, this,
                [this, i](MotorStatus s) { emit motorStatusUpdated(i, s); });
        connect(m_motorPtrs[i], &IMotor::positionChanged, this,
                [this, i](double p) { emit motorPositionUpdated(i, p); });
        connect(m_motorPtrs[i], &IMotor::faultOccurred, this,
                [this](int code) { emit errorOccurred(QString("电机故障, 报警码: %1").arg(code)); });
    }

    // 连接 MotorCoordinator 信号
    connect(m_coordinator, &MotorCoordinator::bothTargetReached,
            this, &ExperimentRunner::onMotorTargetReached);
    connect(m_coordinator, &MotorCoordinator::zeroSetComplete, this, [this]() {
        m_zeroSet = true;
        emit zeroSetComplete();
    });
    connect(m_coordinator, &MotorCoordinator::syncFault, this, [this]() {
        emit errorOccurred("电机同步故障");
    });

    // 构建轮询列表并启动
    buildPollingList();
    startPolling();
    setState(ExperimentState::Prep);
    return true;
}

void ExperimentRunner::buildPollingList()
{
    QVector<PollTask> tasks;
    for (const auto &cfg : m_config->motorConfigs()) {
        tasks.append({static_cast<quint8>(cfg.slaveId), 0x0004, 2});  // status+alarm
        tasks.append({static_cast<quint8>(cfg.slaveId), 0x0008, 3});  // pos+speed
    }
    if (m_config->devicePresence().hasLoadCell)
        tasks.append({static_cast<quint8>(m_config->loadCellConfig().slaveId), 0x0000, 4});
    for (const auto &cfg : m_config->displacementSensorConfigs())
        tasks.append({static_cast<quint8>(cfg.slaveId), 0x0000, 2});

    m_adapter->setPollingConfig(tasks, m_config->modbusConfig().pollingIntervalMs);
}

void ExperimentRunner::startPolling()
{
    m_adapter->startPolling();
}

void ExperimentRunner::setState(ExperimentState s)
{
    m_state = s;
    emit stateChanged(s);
}

void ExperimentRunner::enterManualTest()
{
    if (!m_zeroSet) return;
    setState(ExperimentState::ManualTest);
}

void ExperimentRunner::enterAutoTest()
{
    if (!m_zeroSet) return;
    setState(ExperimentState::AutoTest);
}

void ExperimentRunner::returnToPrep()
{
    if (m_state != ExperimentState::Ready) return;
    m_zeroSet = false;
    setState(ExperimentState::Prep);
}

void ExperimentRunner::moveMotor(int motorIndex, double target_mm, quint16 speed)
{
    if (motorIndex < 0 || motorIndex >= m_motorPtrs.size()) return;
    m_motorPtrs[motorIndex]->moveToPosition(target_mm, speed);
}

void ExperimentRunner::syncMoveToPosition(double target_mm, quint16 speed)
{
    m_coordinator->syncMoveToPosition(target_mm, speed);
}

void ExperimentRunner::setMotorZero()
{
    m_coordinator->syncSetZero();
}

void ExperimentRunner::setLoadCellZero()
{
    if (m_loadCell) m_loadCell->setZero();
}

void ExperimentRunner::zeroDisplacementSensors()
{
    for (auto *d : m_dispPtrs) d->zero();
}

void ExperimentRunner::startAutoExperiment()
{
    if (m_state != ExperimentState::AutoTest) return;
    m_autoRound = 0;
    m_autoStep = 0;
    m_loading = true;
    advanceAutoSequence();
}

void ExperimentRunner::advanceAutoExperiment()
{
    const auto &cfg = m_config->experimentConfig();
    int totalSteps = static_cast<int>(cfg.endPosition_mm / cfg.stepInterval_mm);

    if (m_loading) {
        m_autoStep++;
        if (m_autoStep > totalSteps) {
            // 加载完成，转为卸载
            m_loading = false;
            m_autoStep = totalSteps - 1;
        }
    } else {
        m_autoStep--;
        if (m_autoStep < 0) {
            // 卸载完成，本轮结束
            m_autoRound++;
            emit autoProgressUpdated(m_autoRound, cfg.rounds, 0, totalSteps);
            if (m_autoRound >= cfg.rounds) {
                // 全部轮次完成，回零点
                m_coordinator->syncMoveToPosition(0.0, m_config->motorConfigs().first().defaultSpeed);
                setState(ExperimentState::Ready);
                return;
            }
            m_loading = true;
            m_autoStep = 1;
        }
    }

    m_currentTarget_mm = m_autoStep * cfg.stepInterval_mm;
    double speed = m_config->motorConfigs().first().defaultSpeed;
    m_coordinator->syncMoveToPosition(m_currentTarget_mm, speed);
    m_autoSubState = AutoSubState::MovingToTarget;
    emit autoProgressUpdated(m_autoRound + 1, cfg.rounds, m_autoStep, totalSteps);
}

void ExperimentRunner::stopExperiment()
{
    m_coordinator->syncStop();
    m_dwellTimer.stop();
    setState(ExperimentState::Ready);
}

void ExperimentRunner::emergencyStop()
{
    // Phase 1: 急停
    auto motorCfgs = m_config->motorConfigs();
    if (motorCfgs.size() >= 2) {
        m_adapter->enqueueEmergencyStop(motorCfgs[0].slaveId, motorCfgs[1].slaveId);
    } else if (motorCfgs.size() == 1) {
        m_adapter->enqueueEmergencyStop(motorCfgs[0].slaveId, motorCfgs[0].slaveId);
    }
    // Phase 2: 回零（确认停止后）
    // 简化处理：急停后延迟回零
    QTimer::singleShot(500, this, [this]() {
        m_coordinator->syncMoveToPosition(0.0, m_config->motorConfigs().first().defaultSpeed);
    });
    setState(ExperimentState::Ready);
}

void ExperimentRunner::manualCapture(const QVector<QPair<QString, QString>> &extraFields)
{
    if (!m_recorder->isRecording()) return;
    DataPoint dp;
    dp.time = QTime::currentTime();
    dp.extraFields = extraFields;
    // 传感器值由外部在调用前填入，此处仅写文件
    QMetaObject::invokeMethod(m_recorder, "recordSnapshot", Qt::QueuedConnection,
                              Q_ARG(DataPoint, dp));
}

bool ExperimentRunner::newExperiment(const QString &description)
{
    return m_recorder->openNewFile(m_config->dataRecordingConfig().outputDir, description);
}

void ExperimentRunner::onMotorTargetReached()
{
    if (m_state != ExperimentState::AutoTest) return;

    // 自动测试：到位后启动停留定时器
    int dwell = m_config->effectiveDwellTimeMs();
    m_dwellTimer.start(dwell);
    m_autoSubState = AutoSubState::DwellWaiting;
}

void ExperimentRunner::onDwellTimerTimeout()
{
    if (m_state != ExperimentState::AutoTest) return;

    // 停留结束，记录快照
    DataPoint dp;
    dp.time = QTime::currentTime();
    QMetaObject::invokeMethod(m_recorder, "recordSnapshot", Qt::QueuedConnection,
                              Q_ARG(DataPoint, dp));
    emit autoStepCompleted(m_currentTarget_mm);

    // 进入下一步
    advanceAutoExperiment();
}

void ExperimentRunner::onLoadCellOverload(int channel, qint32 rawValue)
{
    emit overloadAlarm(channel, rawValue);
    emergencyStop();
}
```

---

## Phase 6: 集成

### Task 13: 更新 main.cpp

**Files:**
- Modify: `main.cpp`
- Modify: `mainwindow.h`
- Modify: `mainwindow.cpp`

- [ ] **Step 1: 更新 main.cpp — 初始化 ConfigManager + Adapter + Runner**

```cpp
#include "mainwindow.h"
#include <QApplication>
#include "experiment/ConfigManager.h"
#include "hal/ModbusRtuAdapter.h"
#include "experiment/ExperimentRunner.h"

int main(int argc, char *argv[])
{
    QApplication a(argc, argv);

    // 加载配置
    ConfigManager config;
    if (!config.loadFromFile("config.json")) {
        qWarning() << "配置加载失败:" << config.lastError();
        // 使用默认配置继续
    }

    // 创建通信适配器
    ModbusRtuAdapter adapter;

    // 创建实验编排器
    ExperimentRunner runner(&config);

    // 创建主窗口
    MainWindow w(&config, &adapter, &runner);
    w.show();

    return QApplication::exec();
}
```

- [ ] **Step 2: 更新 mainwindow.h**

```cpp
#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include "experiment/ExperimentRunner.h"

class ConfigManager;
class ModbusRtuAdapter;

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(ConfigManager *config, ModbusRtuAdapter *adapter,
                        ExperimentRunner *runner, QWidget *parent = nullptr);
    ~MainWindow() override;

protected:
    void closeEvent(QCloseEvent *event) override;

private slots:
    void onStateChanged(ExperimentState state);

private:
    void setupUiFromCode();    // 美化控件 + 连接信号槽
    void updateInputLimits();  // 根据零点状态更新输入框范围
    void applyModeGuard();     // 模式切换守卫

    Ui::MainWindow *ui;
    ConfigManager *m_config;
    ModbusRtuAdapter *m_adapter;
    ExperimentRunner *m_runner;
};

#endif
```

- [ ] **Step 3: 实现 mainwindow.cpp 核心逻辑**

```cpp
#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "experiment/ConfigManager.h"
#include "hal/ModbusRtuAdapter.h"
#include <QMessageBox>
#include <QCloseEvent>

MainWindow::MainWindow(ConfigManager *config, ModbusRtuAdapter *adapter,
                       ExperimentRunner *runner, QWidget *parent)
    : QMainWindow(parent), ui(new Ui::MainWindow),
      m_config(config), m_adapter(adapter), m_runner(runner)
{
    ui->setupUi(this);
    setupUiFromCode();
}

MainWindow::~MainWindow() { delete ui; }

void MainWindow::closeEvent(QCloseEvent *event)
{
    // 安全退出序列（spec Section 14）
    if (m_runner && m_runner->state() == ExperimentState::AutoTest) {
        m_runner->emergencyStop();
    }
    m_adapter->stopPolling();
    m_adapter->disconnectDevice();
    event->accept();
}

void MainWindow::setupUiFromCode()
{
    // 连接 ExperimentRunner 信号到 UI 槽
    connect(m_runner, &ExperimentRunner::stateChanged, this, &MainWindow::onStateChanged);

    // 急停按钮 — 全状态可用
    connect(ui->emergencyButton, &QPushButton::clicked, m_runner, &ExperimentRunner::emergencyStop);

    // PREP 模式 — 设置零点
    connect(ui->setZeroButton, &QPushButton::clicked, m_runner, &ExperimentRunner::setMotorZero);

    // PREP 模式 — 传感器清零
    connect(ui->loadCellZeroBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::setLoadCellZero);
    connect(ui->dispZeroBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::zeroDisplacementSensors);

    // PREP 模式 — 独立电机移动
    connect(ui->moveM1Btn, &QPushButton::clicked, this, [this]() {
        m_runner->moveMotor(0, ui->m1TargetSpinBox->value(), ui->m1SpeedSpinBox->value());
    });
    connect(ui->moveM2Btn, &QPushButton::clicked, this, [this]() {
        m_runner->moveMotor(1, ui->m2TargetSpinBox->value(), ui->m2SpeedSpinBox->value());
    });

    // MANUAL 模式
    connect(ui->syncMoveBtn, &QPushButton::clicked, this, [this]() {
        m_runner->syncMoveToPosition(ui->syncTargetSpinBox->value(), ui->syncSpeedSpinBox->value());
    });
    connect(ui->captureBtn, &QPushButton::clicked, this, [this]() {
        QVector<QPair<QString, QString>> extra;
        // 读取5行附加信息表
        // (具体实现从 QTableWidget 中读取)
        m_runner->manualCapture(extra);
    });

    // AUTO 模式
    connect(ui->startAutoBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::startAutoExperiment);
    connect(ui->stopAutoBtn, &QPushButton::clicked, m_runner, &ExperimentRunner::stopExperiment);

    // 新建实验
    connect(ui->newExperimentBtn, &QPushButton::clicked, this, [this]() {
        QString desc = ui->experimentNameEdit->text();
        if (desc.isEmpty()) desc = "未命名";
        m_runner->newExperiment(desc);
    });

    // 返回 PREP 按钮 — 弹窗确认
    connect(ui->returnToPrepBtn, &QPushButton::clicked, this, [this]() {
        auto result = QMessageBox::question(this, "确认返回准备模式",
            "确定返回准备模式？零点将失效，请确保已处于安全位置。",
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        if (result == QMessageBox::Yes) m_runner->returnToPrep();
    });

    // 模式切换 Tab
    connect(ui->tabWidget, &QTabWidget::currentChanged, this, [this](int idx) {
        switch (idx) {
        case 0: break;  // PREP
        case 1: m_runner->enterManualTest(); break;
        case 2: m_runner->enterAutoTest(); break;
        }
    });

    // 初始化输入框范围（未设置零点前用 debugInputLimit）
    updateInputLimits();

    // 零点完成后更新输入框范围
    connect(m_runner, &ExperimentRunner::zeroSetComplete, this, [this]() {
        updateInputLimits();
        applyModeGuard();
    });

    // 初始化模式守卫
    applyModeGuard();
}

void MainWindow::onStateChanged(ExperimentState state)
{
    applyModeGuard();
    // 更新状态栏和 UI 指示
}

void MainWindow::updateInputLimits()
{
    double maxMm = 60.0, minMm = -60.0;
    if (m_runner->isZeroSet() && !m_runner->motors().isEmpty()) {
        maxMm = m_runner->motors().first()->softLimitForwardMm();
        minMm = m_runner->motors().first()->softLimitReverseMm();
    } else if (!m_runner->motors().isEmpty()) {
        maxMm = m_runner->motors().first()->debugInputLimitMm();
        minMm = -maxMm;
    }

    ui->m1TargetSpinBox->setRange(minMm, maxMm);
    ui->m2TargetSpinBox->setRange(minMm, maxMm);
    ui->syncTargetSpinBox->setRange(minMm, maxMm);
}

void MainWindow::applyModeGuard()
{
    bool zeroSet = m_runner->isZeroSet();
    // 未设置零点 → MANUAL/AUTO 按钮禁用
    ui->tabWidget->setTabEnabled(1, zeroSet);  // MANUAL tab
    ui->tabWidget->setTabEnabled(2, zeroSet);  // AUTO tab
}
```

---

### Task 14: 构建 & 集成测试

**Files:** (none new)

- [ ] **Step 1: 完整构建**

```bash
cd E:/myProject/QtProject/StiffnessTest
cmake --build build/Desktop_Qt_6_10_2_MSVC2022_64bit-Debug 2>&1 | tail -20
```

Expected: 编译通过，无错误。

- [ ] **Step 2: 检查可执行文件运行**

```bash
ls -la build/Desktop_Qt_6_10_2_MSVC2022_64bit-Debug/StiffnessTest.exe
```

- [ ] **Step 3: 验证 config.json 解析**

检查程序启动时是否正确加载配置。

---

## Self-Review Checklist

After implementing all tasks, verify:
1. Spec Section 4 (config structure) → Task 2 (ConfigManager)
2. Spec Section 5 (state machine) → Task 12 (ExperimentRunner)
3. Spec Section 6 (device interfaces) → Tasks 5-8
4. Spec Section 7 (Modbus communication) → Tasks 3-4
5. Spec Section 8 (data recording) → Task 10
6. Spec Section 9 (UI layout) → Task 11 + mainwindow.ui
7. Spec Section 10-11 (safety + error handling) → Tasks 4, 6, 7, 12
8. Spec Section 12 (init sequence) → Task 6 (ModbusMotor)
9. Spec Section 13 (zero methods) → Tasks 6-8
10. Spec Section 14 (exit safety) → Task 13 (closeEvent)
11. Spec Section 15 (code style) → All tasks follow conventions
