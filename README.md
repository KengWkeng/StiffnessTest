# StiffnessTest（刚度测试系统）

Qt/C++ 单进程桌面程序：通过 **Modbus RTU** 控制一对电机，并采集力传感器与位移传感器。电机寄存器布局、控制字语义及位移清零帧含厂家自定义细节。

当前默认分支：`master`（文档对照提交 `0597f052eb03112e708da3da4867e0617b3d9423`，「优化125%比例缩放」，2026-06-03）。

## 文档入口

| 文档 | 说明 |
|------|------|
| **[docs/PROJECT.md](docs/PROJECT.md)** | **项目总文档**（架构、协议、状态机、线程模型、界面耦合、已知问题） |
| [modbus文档.md](modbus文档.md) | 协议/寄存器说明（电机 PA_*、力传感器、位移清零帧） |
| [docs/superpowers/](docs/superpowers/) | 历史设计稿与实现计划（脚手架材料，非现行架构说明） |

## 依赖与构建

依据仓库根目录 `CMakeLists.txt`：

- CMake ≥ 3.19
- Qt 6.5+，组件：`Core`、`Widgets`、`SerialBus`、`Charts`
- 目标名：`StiffnessTest`（`WIN32` / `MACOSX_BUNDLE`）

示例：

```bash
cmake -S . -B build
cmake --build build
```

**注意：** `CMakeLists.txt` 将 `app.rc` 列入可执行文件源，但当前仓库树中**不存在** `app.rc`。在未自行补齐该文件或修改 CMake 的情况下，构建可能失败。本文档不修改业务代码或 CMake。

## 运行注意

`main.cpp` 在 GUI 线程构造 `ConfigManager`、`ModbusRtuAdapter`、`ExperimentRunner`，并注入 `MainWindow`。程序**不**自动加载配置、**不**自动连接串口；需在界面中选择配置文件并连接。

## 配置文件

仓库内有两份 JSON 配置，**从站号不一致**，请按实际接线选用，勿混用：

| 文件 | 电机 slave | 力传感器 | 位移传感器 | 说明 |
|------|------------|----------|------------|------|
| **AllDevice.json** | Motor_Left=**1**，Motor_Right=**2** | **3** | Sensor_1=**4**，Sensor_2=**5**（2 号位移 `reverseReading=true`） | 完整双电机 + 双位移 |
| **config.json** | Motor_Left=**5**（仅一台） | **3** | Sensor_1=**2** | 精简集，从站号与 AllDevice 不同 |

共同默认串口段（两份 JSON 一致）：`COM5`、`38400`、`8N1`；Modbus 段写明 `timeoutMs=500`、`numberOfRetries=3`、`pollingIntervalMs=100`；`autoTest` 为终点 5 mm、步距 1 mm、3 轮、停留 1000 ms。  
**实现侧注意：** 适配器连接时会用硬编码 `200 ms` 超时与 `1` 次重试覆盖 JSON 中的 timeout/retry（见 [docs/PROJECT.md](docs/PROJECT.md)「已知问题」）。

## 仓库结构（摘要）

```
hal/           Modbus RTU 适配与类型定义
devices/       IMotor / ILoadCell / IDisplacementSensor 及 Modbus 实现
experiment/    ConfigManager、ExperimentRunner、MotorCoordinator、DataRecorder
mainwindow.*   Qt Widgets 界面
AllDevice.json / config.json
modbus文档.md
docs/          项目文档与历史 superpowers 材料
```

## 许可与范围

本文档仅描述本仓库现有实现，不包含未合入的统一测控架构方案，亦不提供未核对的操作手册或硬件接线图。
