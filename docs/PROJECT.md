# StiffnessTest 项目总文档

> 对照仓库：`https://github.com/KengWkeng/StiffnessTest`  
> 默认分支：`master` @ `0597f052eb03112e708da3da4867e0617b3d9423`（2026-06-03，「优化125%比例缩放」）  
> 本文档为**现有源码的事实性说明**，不把群组讨论中的统一测控架构（如 `mc_contract` / `mc_core` 等）写成已实现功能。

相关入口：[README.md](../README.md) · [modbus文档.md](../modbus文档.md)

---

## 1. 模块与目录

单进程 Qt Widgets 应用，目录按职责大致划分如下：

| 路径 | 职责 |
|------|------|
| `main.cpp` | 创建 `ConfigManager`、`ModbusRtuAdapter`、`ExperimentRunner` 与 `MainWindow`；不自动加载配置、不自动连接 |
| `mainwindow.h` / `.cpp` / `.ui` | 人机界面、模式守卫、散点图与状态灯 |
| `hal/ModbusRtuAdapter.*` | `QModbusRtuSerialClient` 传输适配：连接、P0/P1/P2 命令队列、burst 轮询、半双工串行收发 |
| `hal/ModbusTypes.h` | `MotorStatus`、`ControlWord`、`CommandPriority`、`ModbusCommand`、`PollTask` |
| `devices/IMotor.h` 等 | 能力接口：`IMotor`、`ILoadCell`、`IDisplacementSensor` |
| `devices/ModbusMotor.*` 等 | Modbus 设备实现；`MotorRegs` 厂家寄存器映射；`ZeroStep` 置零步骤 |
| `experiment/ConfigManager.*` | JSON 配置加载与设备存在性标志 |
| `experiment/ExperimentRunner.*` | 实验工艺状态机、设备装配、轮询任务表、急停确认 |
| `experiment/MotorCoordinator.*` | 双轴同步到位汇合 |
| `experiment/DataRecorder.*` | CSV 记录（独立工作线程） |
| `AllDevice.json` / `config.json` | 设备与实验参数（**从站号不一致，见下节**） |
| `docs/superpowers/` | 历史设计/计划 HTML 与 Markdown，**不是**现行运行时架构 |

构建：`CMakeLists.txt` 要求 CMake ≥ 3.19、Qt 6.5+（Core / Widgets / SerialBus / Charts）。源列表包含 `app.rc`，但仓库中**缺失**该文件，构建可能因此失败（未改 CMake，仅记录事实）。

---

## 2. 协议与厂家寄存器

### 2.1 传输与功能码

- 物理层：RS-485 半双工，配置示例为 `38400 8N1`（见 JSON）。
- 客户端：`QModbusRtuSerialClient`（保持寄存器）。
- 读写：读 FC **03**，写单寄存器 FC **06**，写多寄存器 FC **0x10**（源码与 `modbus文档.md` 示例一致）。
- **32 位值高字在前**：设备侧解析均为 `(values[0] << 16) | values[1]`（电机位置、力值、位移）。

### 2.2 电机（`MotorRegs` / `ControlWord`）

厂家 PA_* 映射见 `devices/ModbusMotor.h` 与根目录 `modbus文档.md`。常用项：

| 符号 | 地址 | 用途 |
|------|------|------|
| `PA_004_STATUS` | 0x0004 | 运行状态字（RO） |
| `PA_005_ALARM` | 0x0005 | 报警 |
| `PA_008_CURPOS_H` | 0x0008 | 当前位置高/低字（+ 速度批量读） |
| `PA_036_SPEED` | 0x0036 | 定位速度 |
| `PA_037_TARGET_H` | 0x0037 | 定位目标 32 位 |
| `PA_04E_CONTROL` | 0x004E | 控制字 |

控制字（`hal/ModbusTypes.h`）：

- 绝对位置启动：`POSITIONING | ABSOLUTE` = **0x03**
- 回零：**0x10**
- 停止：**0x20**
- 急停：**0x40**

状态字位 0–6：到位、回零完成、运行、故障、使能、正软限位、负软限位（界面按位显示）。

脉冲常数硬编码：`MotorConfig::kPulsesPerMm = 100000.0`（注释：25000 pulses/rev ÷ 0.25 mm/rev）。

置零：`ModbusMotor::ZeroStep` 状态机（写回零方式 35 → 触发回零 → 写软限位 → 使能软限位）。

### 2.3 力传感器

- 单 slave；读 0x0000 起 4 个寄存器（两路 32 位有符号）。
- 原始值按「克」理解后乘 **0.0098** 转为牛顿（`ModbusLoadCell.cpp`）。
- 报警阈值来自配置 `rawAlarmLimit`（AllDevice/config 中为 9800.0）。

### 2.4 位移传感器

- 每传感器独立 slave；读 FC03 @ 0，长度 2。
- **硬件清零**：FC06 @ **0x0800** = **0xAB56**（`ModbusDisplacementSensor` / `modbus文档.md`）。

### 2.5 配置从站号（务必区分）

**AllDevice.json**（完整）：

- 串口：COM5，38400，8N1
- Modbus 字段：timeout 500 / retries 3 / poll 100 ms
- 电机：Left=1，Right=2
- 力：3（`rawAlarmLimit` 9800）
- 位移：4 / 5（Sensor_2 `reverseReading=true`）
- autoTest：终点 5 mm，步距 1 mm，3 轮，dwell 1000 ms

**config.json**（精简）：

- 串口/Modbus/autoTest 字段与上类似
- 电机：仅 Motor_Left，**slaveId=5**
- 力：3
- 位移：仅 Sensor_1，**slaveId=2**

两份配置从站号不同，误用会导致读写错站。

命令优先级：`CommandPriority::Emergency`（P0）/ `User`（P1）/ `Poll`（P2），适配器按优先级出队；轮询以 burst 方式在空闲时发送。

---

## 3. 实验状态机

`ExperimentState`（`experiment/ExperimentRunner.h`）：

`Idle` → `Init` → `Prep` → `Ready` → `ManualTest` | `AutoTest`；异常进入 `Error`。

自动子状态 `AutoSubState`：`Idle` / `MovingToTarget` / `DwellWaiting` / `Completed`。

行为要点（开环位置楼梯）：

- Prep：单电机独立点动；手动/自动：`MotorCoordinator` 同步双轴到位。
- 自动：按 `endPosition_mm` / `stepInterval_mm` / `rounds` 加载-卸载楼梯；到位后 dwell，有效停留时间 ≥ **2 × 轮询周期**（`ConfigManager::effectiveDwellTimeMs`）。
- 停留期间使用轮询更新的力/位移缓存快照写入记录。
- 启动前若物理位置不在零点附近，先安全回零再进入正式步进。
- 急停：先发急停控制字，再由轮询确认停止后处理回零等后续逻辑。

模式进入/切页锁定等**人机守卫**目前写在 `MainWindow`（见第 5 节），与 Runner 内设备/协议会话不是同一台状态机。

---

## 4. 线程模型

| 对象 | 实际线程 |
|------|----------|
| `MainWindow`、适配器、设备、`MotorCoordinator`、`ExperimentRunner` | **GUI 线程**（`main` 中直接构造；适配器注释写明 `QSerialPort` 在调用线程创建） |
| `DataRecorder` | **唯一**真正 `moveToThread` 的工作线程（`ExperimentRunner` 构造时创建并手动管理生命周期） |

说明：

- 代码或历史设计中若出现 Threads 1/2/3 之类划分，**与当前实现不符**；除记录线程外，总线收发与试验逻辑均在 GUI 线程。
- 无独立 logger 模块；日志主要依赖界面行内错误 / 弹窗及常规 Qt 调试输出。
- CSV 输出目录：`./result`（`ExperimentRunner` → `DataRecorder::openNewFile("./result", …)`）。

---

## 5. 界面耦合

- 界面：`MainWindow` + `mainwindow.ui`（`.ui` 体量大，本文**未**逐控件通读；下列依据 `mainwindow.h` 与 `mainwindow.cpp` 已核对部分）。
- 数据图：`QChart` + `QScatterSeries`，力-位移散点 **F1-D1 / F2-D2**（工艺 XY 曲线，非时间序列示波）。
- 指示：每电机 **7 位**状态灯（到位/回零完成/运行/故障/使能/正负软限位）；系统通信灯与报警灯。
- 错误：`QMap<QString,QString> m_inlineErrors` 行内错误（同 key 覆盖）；设备掉线去抖弹窗（`m_offlinePopupTimer`）。
- 保护：切页锁定、关闭事件中未归零禁退、首次未设零锁定 MANUAL/AUTO 标签等——**模式守卫在 MainWindow**。
- `MainWindow` 持有配置、适配器与 Runner 指针，直接连接大量业务信号；显示与应用流程尚未分层。

**不确定项：** `mainwindow.ui` 与 `mainwindow.cpp` 后半未完整通读，完整控件清单与部分槽函数细节可能有遗漏，不以未核清单断言。

---

## 6. 已知问题

以下为源码中观察到的问题或一致性缺口，**记为已知问题，并非已修复**：

1. **`busFault` 注释与阈值不一致**  
   `ModbusRtuAdapter.h` 注释写「连续超时≥5次」，实际 `MAX_CONSECUTIVE_TIMEOUTS = 3`。

2. **`disconnected()` 基本未发出**  
   信号在头文件声明，实现中未见对应 `emit disconnected()`（至少在当前 `ModbusRtuAdapter.cpp` 中无发射点）。

3. **JSON 的 timeout/retry 被硬编码覆盖**  
   连接时使用 `ACTUAL_TIMEOUT_MS = 200`、`ACTUAL_RETRIES = 1`，覆盖配置中的 500 ms / 3 次（`ModbusRtuAdapter.cpp`）。

4. **`loadFromFile` 追加不清空**  
   解析 `motors` / `displacementSensors` 时对 `m_motors`、`m_dispSensors` 直接 `append`，重复加载会累积条目。

5. **力传感器存在性默认偏「有」**  
   `DevicePresence::hasLoadCell` 初值为 `false`，但 `LoadCellConfig::slaveId` 默认为 **3**；`parseDevicePresence()` 以 `slaveId > 0` 判定，故即使 JSON 省略 `loadCell` 段，一次成功加载后 `hasLoadCell` 仍会变为 `true`。

6. **`app.rc` 缺失**  
   CMake 引用但仓库无此文件，影响可复现构建。

---

## 7. 能力接口一览

- `devices/IMotor.h`：初始化、点位运动、停/急停、清急停、置零、请求状态/位置/速度及软限位查询。
- `devices/ILoadCell.h`：力值与清零相关能力。
- `devices/IDisplacementSensor.h`：读数与硬件清零（0x0800=0xAB56）。

实现类：`ModbusMotor`、`ModbusLoadCell`、`ModbusDisplacementSensor`，均依赖 `ModbusRtuAdapter` 提交命令，不直接持有串口。

---

*文档维护说明：仅描述已读源码与配置；未实测的性能指标、完整 UI 控件表、硬件接线不在本文范围。*
