# 刚度测试控制系统 — 设计规格文档

**日期：** 2026-05-29  
**项目：** StiffnessTest  
**语言：** C++17 / Qt 6.10  
**通信：** Modbus RTU (RS-485) via QtSerialBus

---

## 1. 项目目标

基于 Qt/C++ 构建刚度测试控制系统，通过同步控制两台电机驱动丝杆，实现对试样的加载与卸载，并在指定位置采集力-位移传感器数据，完成刚度特性测试。

---

## 2. 系统架构

### 2.1 五层架构

```
Layer 5: UI / Application       MainWindow, ConfigDialog, MonitorWidget, ChartWidget
Layer 4: Experiment             ExperimentRunner (状态机), MotorCoordinator, DataRecorder
Layer 3: Device Abstraction     IMotor, ILoadCell, IDisplacementSensor (纯虚接口)
Layer 2: HAL / Transport        ModbusRtuAdapter (封装 QModbusRtuSerialClient)
Layer 1: Physical               电机×2 + 力传感器×2 + 位移传感器×2 (RS-485 总线)
```

### 2.2 三线程模型

| 线程 | 名称 | 承载组件 | 事件循环 |
|------|------|---------|---------|
| Thread 1 | GUI 主线程 | MainWindow, ExperimentRunner, MotorCoordinator, 所有 UI | QApplication::exec() |
| Thread 2 | Modbus 通信 | ModbusRtuAdapter, QModbusRtuSerialClient, ModbusMotor 等实现类 | QThread::exec() |
| Thread 3 | 数据记录 | DataRecorder | QThread::exec() |

**跨线程通信：** 全部使用 Qt QueuedConnection，无共享可变状态，不使用 mutex。

### 2.3 硬件拓扑

- 单 RS-485 总线（1 个串口）
- 5 个 Modbus 从站：电机1(slave=1) + 电机2(slave=2) + 力传感器(slave=3) + 位移1(slave=4) + 位移2(slave=5)
- 力传感器：单从站，2 通道（寄存器 0x00-0x01 通道1，0x02-0x03 通道2）

---

## 3. 文件目录结构

```
StiffnessTest/
├── hal/
│   ├── ModbusRtuAdapter.h/.cpp    # Modbus 通信适配器（Thread 2）
│   └── ModbusTypes.h              # Command, MotorStatus 等结构体
├── devices/
│   ├── IMotor.h                   # 电机纯虚接口
│   ├── ModbusMotor.h/.cpp         # Modbus 电机实现（Thread 2）
│   ├── ILoadCell.h                # 力传感器纯虚接口
│   ├── ModbusLoadCell.h/.cpp      # Modbus 力传感器实现（Thread 2）
│   ├── IDisplacementSensor.h     # 位移传感器纯虚接口
│   └── ModbusDisplacementSensor.h/.cpp  # Modbus 位移传感器实现（Thread 2）
├── experiment/
│   ├── ExperimentRunner.h/.cpp    # 实验状态机编排（Thread 1）
│   ├── MotorCoordinator.h/.cpp    # 双电机同步控制（Thread 1，纯软逻辑）
│   ├── DataRecorder.h/.cpp        # 数据记录（Thread 3）
│   └── ConfigManager.h/.cpp       # JSON 配置解析
├── ui/
│   ├── MainWindow.h/.cpp          # 主窗口
│   └── mainwindow.ui              # Qt Designer XML 布局
├── main.cpp
└── config.json                    # 系统配置文件
```

---

## 4. 配置文件 (config.json)

### 4.1 完整结构

```json
{
  "serialPort": {
    "portName": "COM3",
    "baudRate": 115200,
    "dataBits": 8,
    "stopBits": 1,
    "parity": "None"
  },
  "modbus": {
    "timeoutMs": 500,
    "numberOfRetries": 3,
    "pollingIntervalMs": 50
  },
  "motors": [
    {
      "name": "Motor_Left",
      "slaveId": 1,
      "defaultSpeed": 100,
      "defaultDirection": 0,
      "pulsesPerRev": 2500,
      "travelPerRev_mm": 0.25,
      "debugInputLimit_mm": 60.0,
      "softLimitForward_mm": 50.0,
      "softLimitReverse_mm": -50.0
    },
    {
      "name": "Motor_Right",
      "slaveId": 2,
      "defaultSpeed": 100,
      "defaultDirection": 0,
      "pulsesPerRev": 2500,
      "travelPerRev_mm": 0.25,
      "debugInputLimit_mm": 60.0,
      "softLimitForward_mm": 50.0,
      "softLimitReverse_mm": -50.0
    }
  ],
  "loadCell": {
    "slaveId": 3,
    "reverseCh1": false,
    "reverseCh2": false,
    "rawAlarmLimit": 1000000
  },
  "displacementSensors": [
    {
      "name": "Disp_1",
      "slaveId": 4,
      "reverseReading": false
    },
    {
      "name": "Disp_2",
      "slaveId": 5,
      "reverseReading": false
    }
  ],
  "experiment": {
    "endPosition_mm": 5.0,
    "stepInterval_mm": 1.0,
    "rounds": 3,
    "dwellTimeMs": 2000,
    "sampleIntervalMs": 50,
    "homingBeforeStart": true
  },
  "dataRecording": {
    "format": "csv",
    "outputDir": "./experiment_data",
    "autoNameByTimestamp": true
  }
}
```

### 4.2 配置参数说明

| 参数 | 说明 |
|------|------|
| `debugInputLimit_mm` | 设置零点前，位置输入框的软件限位（防止调试时误操作） |
| `softLimitForward/Reverse_mm` | 设置零点后写入电机硬件的软限位值 |
| `rawAlarmLimit` | 力传感器原始值报警上限，超限自动急停+回零 |
| `pulsesPerRev / travelPerRev_mm` | 电机距离换算参数 |
| `pollingIntervalMs` | 轮询间隔，内置保护 ≥ 50ms（20Hz 上限） |

### 4.3 电机参数固化（JSON 不可配）

以下参数在代码中定义为常量，不出现在 JSON 配置中：

- 回零方式 = 35（当前位置为原点）
- 限位停车模式 = 1（强制急停）
- 软限位使能 = 1
- 所有寄存器地址映射（PA_004, PA_008, PA_00A, PA_022 等）
- 控制字/状态字位定义

### 4.4 距离换算

```
pulsesPerMm = pulsesPerRev / travelPerRev_mm = 2500 / 0.25 = 10000
pulses = mm × 10000
最小位移 = 1 pulse = 0.0001 mm
```

所有 UI 位置输入使用 mm 单位（4 位小数），内部自动换算为脉冲。

### 4.5 部分硬件加载

JSON 中存在的设备字段才加载对应硬件实例。缺失设备：
- 不在轮询列表中（零开销）
- MotorCoordinator 自动适配可用电机数量
- CSV 数据列动态调整

---

## 5. 状态机设计

### 5.1 主状态流转

```
IDLE → INIT → PREP → READY ⇄ MANUAL_TEST
                    ↕        ⇄ AUTO_TEST
                  ERROR  ←  (任意状态可触发)
```

### 5.2 状态职责

| 状态 | 职责 | 允许操作 |
|------|------|---------|
| **IDLE** | 系统启动，未连接 | 加载配置，连接设备 |
| **INIT** | 自动初始化硬件 | 写方向/速度/限位停车模式（自动完成） |
| **PREP** | 调试准备 | 电机独立运动，设置零点，传感器清零，力传感器置零 |
| **READY** | 零点已设，等待实验 | 开始手动/自动测试，返回 PREP |
| **MANUAL_TEST** | 手动测试 | 同步移动，采集数据，停止，返回零点 |
| **AUTO_TEST** | 自动测试 | 暂停，停止，急停 |
| **ERROR** | 故障状态 | 查看故障信息，尝试恢复 |

### 5.3 控制按钮

| 按钮 | 优先级 | 可用状态 | 行为 |
|------|--------|---------|------|
| 🔴 急停+回零 | P0（最高） | PREP/READY/MANUAL/AUTO | Phase1: 清队列→两电机急停 → Phase2: 确认停止→自动回零 → READY |
| ⏸ 停止 | P1 | MANUAL/AUTO 运行中 | 写停止位 → PAUSED → 可继续或放弃 |
| 🔧 返回 PREP | 低 | READY（仅安全状态） | 弹窗确认 → 零点失效 → 恢复独立控制 |

### 5.4 模式切换守卫

- 未设置零点 → MANUAL/AUTO 按钮禁用
- 运行中 → "返回 PREP" 按钮禁用
- 返回 PREP → 弹窗二次确认："确定返回准备模式？零点将失效，请确保已处于安全位置"
- 每个模式独立实验文件，"新建实验" 清零图表+创建新文件

### 5.5 MANUAL_TEST 与 AUTO_TEST 电机行为

- PREP 模式：电机 1/2 **独立运动**，各自指定目标位置
- MANUAL/AUTO 模式：电机 1/2 **同步运动**，共享同一目标位置

---

## 6. 设备接口设计

### 6.1 IMotor（纯虚接口，继承 QObject）

```cpp
class IMotor : public QObject {
    Q_OBJECT
public:
    // 生命周期
    virtual void initialize() = 0;

    // 运动命令
    virtual void moveToPosition(double target_mm, quint16 speed, bool relative = false) = 0;
    virtual void stop() = 0;
    virtual void emergencyStop() = 0;

    // 零点设置（复合操作：回零35→触发→等待→写软限位→使能）
    virtual void setZero() = 0;

    // 异步查询
    virtual void requestStatus() = 0;
    virtual void requestPosition() = 0;
    virtual void requestSpeed() = 0;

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
```

### 6.2 ModbusMotor 内部封装（不暴露）

- 寄存器地址映射（static constexpr）
- 控制字/状态字位操作
- setZero() 6 步状态机串联
- initialize() 内部：写方向/速度/限位停车
- 轮询回调处理

### 6.3 ILoadCell / IDisplacementSensor（纯虚接口）

```cpp
class ILoadCell : public QObject {
    Q_OBJECT
public:
    virtual void setZero() = 0;       // 软件置零（记录偏移量）
    virtual void requestForce() = 0;  // 异步查询
signals:
    void forceRead(qint32 rawCh1, qint32 rawCh2,   // 原始值（过载保护用）
                   qint32 dispCh1, qint32 dispCh2); // 显示值（减去偏移后）
    void overloadAlarm(int channel, qint32 rawValue);
};

class IDisplacementSensor : public QObject {
    Q_OBJECT
public:
    virtual void zero() = 0;           // Modbus 硬件清零
    virtual void requestDisplacement() = 0;
signals:
    void displacementRead(qint32 value);
    void zeroComplete();
};
```

### 6.4 MotorCoordinator（纯软逻辑，Thread 1）

```cpp
class MotorCoordinator : public QObject {
    Q_OBJECT
public:
    MotorCoordinator(QList<IMotor*> motors);
    void syncMoveToPosition(double target_mm, quint16 speed);
    void syncStop();
    void syncEmergencyStop();
signals:
    void bothTargetReached();
    void syncFault();
private:
    QList<IMotor*> m_motors;
    int m_pendingCount = 0;  // 等待到位的电机数
};
```

---

## 7. Modbus 通信设计

### 7.1 ModbusRtuAdapter

- 运行在 Thread 2，拥有独立事件循环
- 封装 QModbusRtuSerialClient
- 三级优先级命令队列：P0 急停 / P1 用户命令 / P2 轮询
- 每个时隙发送前优先检查 P0/P1 队列

### 7.2 批量寄存器读取

连续地址合并为单次 QModbusDataUnit 请求：

| 设备 | 合并方案 | 节省 |
|------|---------|:----:|
| 电机 | 读 addr=4, count=2（状态+报警） + 读 addr=8, count=3（位置H/L+速度） | 55% |
| 力传感器 | 读 addr=0, count=4（两通道4寄存器合并） | 47% |
| 位移传感器 | 读 addr=0, count=2（已是单次最优） | — |

完整轮询周期：14 次请求 → 7 次（2电机×2 + 力传感器×1 + 位移×2），~200ms → ~100ms。

### 7.3 固定周期轮询

- QTimer 驱动，间隔 = `max(config.pollingIntervalMs, 50)`（20Hz 保护上限）
- 固定顺序轮询全部设备
- 若上一轮未完成时定时器触发 → 跳过
- 命令在轮询任务间隙插入（P0 中断当前请求，P1 在下一个间隙）

### 7.4 超时与重试

- QModbusRtuSerialClient 异步超时，不阻塞任何线程
- 单次超时 = timeoutMs × (retries+1)，最坏 500ms × 4 = 2s
- 超时仅影响当前请求槽位，不影响其他线程
- 连续超时 ≥N 次 → emit busFault() → 进入 ERROR 状态

---

## 8. 数据记录

### 8.1 记录模式

- **手动测试：** 用户点击"采集" → 记录 1 组快照
- **自动测试：** 到位 → 停留 ≥2×pollInterval 等待稳定 → 记录 1 组快照 → 下一步

停留时间保护：`effectiveDwell = max(dwellTimeMs, 2 × pollingIntervalMs)`

### 8.2 CSV 格式

```csv
# 刚度测试数据
# 日期: 2026-05-29
# 说明: 碳纤维试样A
时间,力1,位移1,力2,位移2
14:32:05,1234,0.500,1256,0.502
14:32:12,2456,1.000,2489,1.003
```

### 8.3 文件命名

`{用户输入说明}_{YYYY-MM-DD}_{HH-MM-SS}.csv`

### 8.4 手动模式附加信息表

- 5 行 × 3 列（记录量名称 / 单位 / 数据）
- 每次采集时，表格内容作为扩展列追加到 CSV
- 动态表头保护：新列名不存在 → 追加列；已存在 → 填入对应列；空行 → 跳过
- 自动测试模式不需要此功能

### 8.5 QChart 图表

- F1-D1 散点图 + F2-D2 散点图，分两幅显示
- 每次"新建实验"清零图表
- 自动缩放 + 边界余量，动态容纳所有散点

---

## 9. UI 布局

### 9.1 整体布局（三栏顶部 Tab 切换）

```
┌──────────────────────────────────────────────────────┐
│ [🔴急停+回零]  [PREP] [手动测试] [自动测试]   COM3 ✓ │
├──────────────────────────────┬───────────────────────┤
│ 实时监控区 (~55%)             │ QChart 图表区 (~20%)  │
│  电机状态(M1/M2指示灯+位置)   │  F1-D1 散点图        │
│  传感器数值(力/位移大字显示)  │  F2-D2 散点图        │
│  零点/记录/数据点状态         │                       │
├──────────────────────────────┴───────────────────────┤
│ 控制面板区 (~25%，随 Tab 切换)                         │
│ [新建实验] 实验名称输入                                │
│ PREP: 独立电机控制 + 设置零点 + 传感器清零             │
│ MANUAL: 同步移动 + 采集 + 附加信息表(5×3)              │
│ AUTO: 实验参数 + 开始/暂停/停止 + 进度显示             │
├──────────────────────────────────────────────────────┤
│ 状态栏: 当前模式 | 文件名 | 系统消息                    │
└──────────────────────────────────────────────────────┘
```

### 9.2 实时监控区（最大面积，常驻显示）

- 电机状态指示灯：●运行 / ●停止 / ●故障
- 实时位置/速度数值
- 力传感器：显示值 + 原始值（括号内）
- 位移传感器：当前读数
- 报警限状态指示

### 9.3 控件实现约束

- 所有控件定义在 `mainwindow.ui`（XML 格式）
- 控件属性在 `MainWindow` 构造函数中通过代码美化
- 信号槽在构造或 init 函数中连接

### 9.4 位置输入框保护

- 所有位置输入使用 QDoubleSpinBox，4 位小数
- 未设零点前：范围 = `[-debugInputLimit_mm, +debugInputLimit_mm]`
- 设零点后：动态切换为 `[softLimitReverse_mm, softLimitForward_mm]`
- 越界值自动 clamp，不接受超限输入

---

## 10. 安全机制

### 10.1 三重位置限位

| 层级 | 类型 | 生效时机 |
|------|------|---------|
| Layer 1 | `debugInputLimit_mm`（软件输入框限制） | 未设置零点前 |
| Layer 2 | UI 输入框动态范围 = 硬件软限位值 | 设置零点后 |
| Layer 3 | 电机硬件 PA_046-049 软限位 | 写入硬件后 |

### 10.2 力传感器过载保护

- 每次轮询检查 `|rawValue| > rawAlarmLimit`
- 超限 → 立即执行急停+回零（与急停按钮相同路径）
- 使用原始值检测，不受软件零点偏移影响

### 10.3 未设零点保护

- 未设置零点 → MANUAL/AUTO 模式按钮禁用
- hover 提示："请先在准备模式中设置零点"

---

## 11. 错误处理

### 11.1 三级错误

| 级别 | 触发条件 | 响应 | 恢复 |
|------|---------|------|------|
| **Fatal** | 过载、用户急停 | 急停→回零→READY | 用户确认后继续 |
| **Error** | 电机故障、连续超时、串口断开 | 自动停止→ERROR→弹窗 | 检查硬件后重连 |
| **Warning** | 单次超时、软限位触发、配置解析警告 | 自动重试/状态栏提示 | 自动恢复 |

### 11.2 检测链路

```
Layer 2: QModbusReply::errorOccurred → timeout/CRC 错误
         QSerialPort::errorOccurred → 串口断开
Layer 3: PA_004 Bit3 → 电机故障
         |rawValue| > limit → 力传感器过载
Layer 4: ExperimentRunner 汇总所有 error/fault 信号，统一决策
Layer 5: 状态栏 / QMessageBox / 日志面板通知用户
```

---

## 12. 电机初始化顺序

```
1. 设置默认方向  PA_022 = defaultDirection
2. 设置默认速度  PA_036 = defaultSpeed
3. 设置限位停车  PA_024 = 1 (强制急停)
   ───────── 硬件初始化完成 ─────────
4. 用户手动移动电机到期望零点位置（位置模式）
5. 用户点击"设置零点" → 自动序列:
   a. 写 PA_040 = 35 (回零方式: 当前位置为原点)
   b. 写 PA_04E = 0x10 (触发回零)
   c. 轮询 PA_004 Bit1 = 1 (回零完成)
   d. 写 PA_046/047 = softLimitForward (正向软限位)
   e. 写 PA_048/049 = softLimitReverse (负向软限位)
   f. 写 PA_025 = 1 (使能软限位)
   ✓ 零点设置完成
```

**约束：**
- 软限位必须在回零完成后才能写入和使能
- 回零方式 35 = 固化在代码中
- 不配置 DI0，不使用外部硬件限位/原点开关
- 细分值和加速度由外部调试保存，软件不写入

---

## 13. 置零方式对比

| 设备 | 置零方式 | 实现 |
|------|---------|------|
| 电机 | Modbus 硬件刷写零 | 回零方式35 → 当前位置设为原点（脉冲=0） |
| 位移传感器 | Modbus 硬件清零 | 写寄存器 0x0800 = 0xAB56 |
| 力传感器 | 软件置零 | 记录当前原始值作为偏移量，显示值 = 原始值 − 偏移 |

---

## 14. 退出与析构保护

```
MainWindow::closeEvent / 析构:
  1. 停止实验（若运行中）→ m_experimentRunner->emergencyStop()
  2. 停止轮询 → m_adapter->stopPolling()
  3. 断开 Modbus 连接 → m_adapter->disconnectDevice()
  4. 退出 Thread 2 event loop → quit() + wait(3000)
  5. 退出 Thread 3 event loop → quit() + wait(3000)
  6. DataRecorder flush 缓冲区 → 关闭文件
  7. 关闭串口
  8. 清理对象（线程已停止，安全 delete）
```

ModbusRtuAdapter 析构：abortAll() → close() → delete QModbusRtuSerialClient。
QModbusRtuSerialClient 在 Thread 2 中创建和销毁（moveToThread 保证线程亲和）。

---

## 15. 代码风格约定

- **简洁优先：** 能用 Qt 内置机制（QTimer, QQueue, QStateMachine）不自造轮子
- **事件驱动：** 跨线程全用 QueuedConnection，无 mutex，无共享可变状态
- **异步串联：** 多步操作（setZero 等）用内部状态机 + 信号链推进
- **中文注释：** 头文件说明业务逻辑和注意事项，关键序列标注步骤号
- **析构安全：** 先停逻辑→再停通信→最后清资源，线程安全的析构顺序
- **命名：** 类 PascalCase，方法/变量 camelCase，信号用过去式（targetReached, zeroSetComplete）
- **UI 控件：** 全部定义在 mainwindow.ui XML，构造函数中代码美化

---

## 16. 命名对照（模式名称）

| 代码标识 | 中文显示 | 说明 |
|---------|---------|------|
| PREP | 准备 | 调试准备阶段（非 DEBUG，避免与代码调试混淆） |
| READY | 就绪 | 零点已设置 |
| MANUAL_TEST | 手动测试 | 用户手动控制采集 |
| AUTO_TEST | 自动测试 | 自动执行实验序列 |
| ERROR | 故障 | 异常状态 |
