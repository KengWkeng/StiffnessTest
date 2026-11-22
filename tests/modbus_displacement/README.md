# 新位移协议：最小变更与集成说明

> 统一集成状态：本分支已落实下文Runner轮询地址、失效快照/记录、HAL帧间隔/断线信号及根CTest接线。下文代码片段保留为切片对接说明，不要重复应用。实际合并后结果以 `docs/runtime-v2/validation.md` 为准。

## 交付边界

原协议切片基于 `2b94ffb` 的独立工作树。按用户最新范围，只修改唯一的 `ModbusDisplacementSensor`、必要配置与测试；**没有新建总线、设备管理器、串口调度器或并列适配体系**。原切片未修改主程序、Runner、runtime、RuntimeClient、根CMake或现有HAL；本分支已由统一集成者完成必要接线。

本补丁是已离线验证的组件变更，不等于双进程版本已完成端到端接入。下文列出的Runner/HAL/配置入口接线缺一不可；在接线完成前，不能宣称真实位移采集可用。硬件访问策略仍关闭，没有访问串口、IgH、用户电脑或硬件；没有自动清零/写寄存器；原切片没有单独推送，由统一分支提交。

## 复用的既有管理接口

| 既有接口 | 本轮用法 |
| --- | --- |
| `ModbusDisplacementSensor(const DisplacementSensorConfig&, ModbusRtuAdapter*, QObject*)` | 原构造接口不变，不产生第二种位移设备 |
| `IDisplacementSensor::requestDisplacement()` / `displacementRead(double)` | 原异步查询与mm读数信号保留；只在新有效回复时发数值 |
| `IDisplacementSensor::zero()` / `zeroComplete()` | 为接口兼容保留方法；本轮只读，zero明确报错，不写、不发成功信号 |
| `ModbusRtuAdapter::enqueueCommand(ModbusCommand)` | 仍进入原适配器的原命令队列；跨非RT线程时用Qt投递，不直接碰其QQueue |
| `setPollingConfig(QVector<PollTask>, int)` / `startPolling()` / `stopPolling()` | 仍由原管理者掌握；本类没有轮询定时器。新增单次过期计时器只使数据失效，不发请求 |
| `replyReceived` / `replyError` / `deviceTimeout` / `busFault` / `disconnected` | 沿用原信号匹配站号、地址并更新/清空有效性；断开后拒绝迟到数据 |
| 原 `QModbusRtuSerialClient` / `QModbusDataUnit::HoldingRegisters` | 原Qt串口读取、03功能码、RTU边界/CRC/异常响应校验不另写一套 |
| `ConfigManager::loadFromFile` / `serialPortConfig` / `modbusConfig` / `displacementSensorConfigs` | 原三个配置段和唯一加载器不变；没有额外配置文件加载优先级或迁移框架 |

## 手册核对与解码

核对用户DOCX正文与TXT的相同示例，不依据旧 `modbus文档.md` 推断新协议：38400/8N1、发送帧间隔30ms、03读0x0037两个保持寄存器。高字在前、每字节高位在前（ABCD），32位补码，100nm/计数，输出mm。

- 请求：`01 03 00 37 00 02 75 C5`。
- 正数：`01 03 04 00 01 E2 40 E2 A3` → 123456 → 12.3456mm。
- 负数：`01 03 04 FF FF FF 24 BB FC` → -220 → -0.0220mm。
- 先用无符号32位拼接，再用64位域解释负数，避免有符号左移。反向仅在double毫米值上取负，`INT32_MIN`不溢出，原始计数不变。
- 只接受恰好两个寄存器；错误/过期数据不重发最后一次数值。
- 手册地址设置范围写1..254；当前按正常Modbus单播范围1..247校验，不猜测Qt对保留地址248..254的支持。

## 配置

`configs/modbus-displacement-unconfigured.json` 是同一ConfigManager可解析的未配置示例：串口、站号、新鲜度阈值均null，两个设备disabled。根目录两个历史示例的位移段也已更新，旧COM5和旧位移站号不带入新设备；其他旧设备参数不代表本轮核验过的硬件。

设备内的 `schemaVersion=1`、`rawUnit="0.1um"`、`unit="mm"`、`wordOrder="ABCD"` 必须显式声明，不是顶层EtherCAT清单schema。无旧协议兼容分支；旧scale/address等字段拒绝，而不是默默忽略。启用必须指定真实串口、1..247唯一站号、正的新鲜度阈值；同原总线旧电机/力设备也不能重号。新鲜度阈值需按采样用途确定，本补丁不替现场填值。帧间隔至少30ms；轮询、超时、重试显式设置并校验范围。

**现存入口限制：**`HardwareInventory::parse` 明确禁止 `ethercat_read_only` 清单混入 `displacementSensors` 等串口设备段，且串口必须禁用。本补丁保留并测试这个保护，没有偷偷删字段绕过它。统一集成者需在其本轮运行时配置模式中接入上述同一套字段与校验；不能把本例直接拼到只读清单并声称已接通，也不要另开第二套Modbus配置源。

## 非RT有效性（仅正确性所需）

新增 `DisplacementSample` / `sampleChanged` / `snapshot()` / `acquisitionError` 只服务非RT显示/记录的失效表达。旧纯double信号没有失效语义，不足以阻止Runner缓存永久保持旧值。

- 有效新回复才递增sequence；失效不递增，不发 `displacementRead`，value_mm置NaN。
- 采集回复错误、设备超时、总线故障、断开、销毁、主机接收过期、重复/倒序/未来主机时间戳都会失效。断开后的实例不再接受回复，重连应重建实例。
- `snapshot()` 只可在该QObject所属非RT线程读取，读取时也检查单调年龄；即使事件循环尚未执行过期回调，也不能读出有效旧值。通过signal/slot复制给非RT消费者；不把此Qt结构当RT无锁快照。
- hostTimestampMs是原适配器回复完成时的主机墙钟；hostReceiveMonotonicMs是本对象相对单调起点的接收时间估计（扣除主机排队年龄）。两者均不是传感器物理采样时刻。
- 原适配器没有请求ID/连接epoch，不能证明线缆上迟到回复的归属或物理数据年龄；相同主机毫秒内的重复回复采取保守拒绝，墙钟回拨会使数据失效，不猜测恢复。
- 字段valid只表示这条主机接收数据在本配置下可显示/记录，不代表标定有效、真实硬件已验证、与EtherCAT同步或可作实时闭环反馈。模拟测试中的数据全部为TEST_SIMULATION。

## 统一集成者需完成的精确接线（本补丁没有代改）

### 1. Runner建实例、名字映射、轮询均过滤未配置设备

在原 `ExperimentRunner::initialize` 的位移for循环、`buildDeviceNameMap` 的位移for循环使用同一过滤：

```cpp
QString error;
if (!cfg.ready(error)) continue;
```

将 `buildPollingList` 原位移 `0x0000, 2` 片段替换为：

```cpp
for (const auto &cfg : m_config->displacementSensorConfigs()) {
    QString error;
    if (!cfg.ready(error)) continue;
    const auto read = ModbusDisplacementSensor::readCommand(static_cast<quint8>(cfg.slaveId));
    tasks.append({read.slaveId, read.startAddress, read.readCount});
}
// 仍调用原来的setPollingConfig/startPolling，不新增轮询或串口线程。
```

不要仅依赖设备自身拒绝请求：原Runner直接构造PollTask，不过滤会向未配置站号0轮询旧地址。

### 2. Runner显示/记录必须接失效信号

替换 `connectDisp` 内只缓存 `displacementRead` 的连接，避免失效后仍永久记录旧值：

```cpp
connect(disp, &ModbusDisplacementSensor::sampleChanged, this,
        [this, idx](DisplacementSample sample) {
    const double v = sample.valid ? sample.value_mm
                                 : std::numeric_limits<double>::quiet_NaN();
    if (idx == 0) m_cachedDispSensor1 = v;
    else if (idx == 1) m_cachedDispSensor2 = v;
    emit displacementUpdated(idx, v);
});
connect(disp, &ModbusDisplacementSensor::acquisitionError,
        this, &ExperimentRunner::errorOccurred);
```

新增 `<limits>`，缓存初值/重连重置值也应为NaN。`onDwellTimerTimeout`、`manualCapture` 取数时需读取该设备owner线程的 `snapshot()` 并判断valid，而非仅相信旧缓存；跨线程用Qt消息传递快照，不直接调用，绝不让RT周期等待Qt。CSV应保留无效/空值语义，不把NaN改成0或前一次值。

本轮拒绝位移写入：`zeroDisplacementSensors` 可直接发“本版只读，未清零”错误并返回，禁用对应清零按钮；不得补发旧0x0800或新0x0036写帧。

### 3. 原HAL仅补参数应用和断开信号，不重写调度

在原 `ModbusRtuAdapter::connectToDevice` 创建 `m_client` 后、connectDevice前添加：

```cpp
m_client->setInterFrameDelay(modbusCfg.interFrameDelayMs * 1000); // Qt参数单位us，配置单位ms。
```

**必要：**现有setPollingConfig最低50ms只限制burst起点，burst内部立即链式读下一设备，不能满足手册30ms帧间隔；必须让同一Qt RTU客户端落实inter-frame delay，不另建调度器。真实总线间隔以后需授权后用抓包核验，本轮没有测过。

旧HAL实际忽略timeout/retry配置，写死200ms/1。示例暂与其一致；要让配置真实生效，将原两处ACTUAL常量使用改为：

```cpp
m_timeoutMs = modbusCfg.timeoutMs;
m_numberOfRetries = modbusCfg.numberOfRetries;
// 原setTimeout/setNumberOfRetries位置：
m_client->setTimeout(m_timeoutMs);
m_client->setNumberOfRetries(m_numberOfRetries);
```

原 `disconnectDevice` 声明了disconnected信号却从不发；在函数尾添加 `emit disconnected();`。若需要覆盖非主动断线，在客户端 `stateChanged` 的UnconnectedState分支同样通知。否则本类只能靠旧timeout或新鲜度上限失效，不能声称立即感知所有断线。原错误处理的deviceTimeout通知已复用，无需重写失败/重试调度。

### 4. 根CMake

生产原目标已包含sensor/ConfigManager文件，无需添加生产文件或库。要加入根ctest，在原BUILD_TESTING分支添加：

```cmake
add_subdirectory(tests/modbus_displacement)
```

独立测试目录也可单独构建，未改根CMake。测试链接的是**原HAL实现**，没有替代生产适配器的测试架构。

## 已执行的离线验证

Qt6.8.2 / GCC14.2：独立ctest 1/1通过（QtTest共17项含数据行及初始化/收尾），UBSan无报错；原主程序及附加工具完整构建通过，原有ctest 20/20通过。

```sh
cmake -S tests/modbus_displacement -B /workspace/build-modbus-v2 -DMODBUS_TEST_UBSAN=ON
cmake --build /workspace/build-modbus-v2 -j4
ctest --test-dir /workspace/build-modbus-v2 --output-on-failure
cmake -S . -B /workspace/build-modbus-v2-regression -DBUILD_TESTING=ON
cmake --build /workspace/build-modbus-v2-regression -j6
QT_QPA_PLATFORM=offscreen ctest --test-dir /workspace/build-modbus-v2-regression --output-on-failure
```

覆盖手册请求/正负数向量与独立CRC核算、ABCD、0/单计数/INT32边界/反向、精确字数、错站/错地址、协议错误通知/超时/总线故障/断开/销毁、重复/倒序/未来/过期主机时间、无事件处理时过期、disabled/null配置、保留地址/旧字段/单位/字序/帧间隔/同总线重号校验、Qt跨非RT线程原适配器信号路径、无清零成功/无寄存器写入。

CRC测试仅核算手册固定向量和翻位样本，不是实测Qt串口收发，更不宣称测试了物理线路坏CRC、异常帧或实际30ms间隔。软件错误路径经原适配器信号注入，无物理设备、无独立仿真总线。没有验证新runtime端到端UI/CSV接线、真实位移精度、物理时间同步或实时控制性能。
