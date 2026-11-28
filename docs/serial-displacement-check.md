# 位移串口配置与帧格式核验

时间：2026-11-23 20:50–20:51 Asia/Shanghai（CST）  
主机：liumj-Ubuntu，工程 `/home/liumj/projects/StiffnessTest-ethercat-first`  
本轮只改两份硬件 JSON、核心测试断言和说明文档，未改电机/IO/协议代码，未推送，未启动 EtherCAT，未写位移零点。

## 结论

1. 用户看到的 `ttyusb0` 实际设备节点是 **`/dev/ttyUSB0`**（大小写敏感）。浏览器里 “FT232R USB UART (ttyUSB0) 已配对” 只表示 Web Serial 配对过，当时并不占用端口。
2. 一块 USB-RS485 转接器上两台位移计（站号 1 和 2）应配成 **同一条 bus 下的两个 sensors**，不是两个 `ttyUSB0` 实例。
3. 配置里建议填写稳定路径  
   `/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B0049UNK-if00-port0`  
   已核验该符号链接指向 `/dev/ttyUSB0`。
4. 已在下面两份现行硬件配置中启用该总线和两个站号；`config.ethercat.offline.json` 保持全禁用，未改历史配置。
5. 用户提供的两条查询帧 CRC、功能码、起始寄存器和长度与现有软件规则一致。
6. 只读 FC03 查询已成功读到两站响应；查询进程已退出并释放串口。

## 应使用的配置与填写值

程序仍需在界面里「加载配置」后才会使用新内容。当前推荐：

- 使能/运动测试：`/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-enabled.json`（`allowMotion=true`，其余伺服/IO 参数未改）
- 只连接读取：`/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-readonly.json`（`allowMotion=false`）
- 离线配置仍禁用位移，未改：`/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.offline.json`

两份硬件配置的位移段相同（约第 79–97 行）：

- 一条 bus：`enabled=true`
- `port=/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B0049UNK-if00-port0`（对应 `/dev/ttyUSB0`）
- `38400 8N1`（`dataBits=8`，`parity=none`，`stopBits=1`）。波特率来自既有位移手册/原配置，不能从查询帧本身推断；软件会按该配置打开串口。
- `frameGapMs=30`，`responseTimeoutMs=200`，`retries=1`
- `DisplacementSensor_1`：`enabled=true`，`station=1`
- `DisplacementSensor_2`：`enabled=true`，`station=2`

修改前备份（不影响运行）：

`/home/liumj/projects/StiffnessTest-ethercat-first/logs/config-backups/20261123-205023/`

若程序已经打开并加载过旧配置：先点「断开连接」，再重新「加载配置」选上述文件。加载后若当时已连接，位移轮询会在下次成功连接时打开串口。本轮检查时本机没有正在运行的 `StiffnessTest` 进程。

## 串口身份与权限

- 设备：`/dev/ttyUSB0`，`crw-rw---- root:dialout 660`（2026-11-23 20:40 CST 起出现）
- 用户 `liumj` 在 `dialout` 组，权限足够，未改系统权限
- USB：`Bus 001 Device 006: ID 0403:6001 FTDI FT232R USB UART`，序列号 `B0049UNK`
- 查询前 `/proc` 中无进程持有该串口；查询以 `exclusive=True` 打开，结束后已关闭，无残留读取进程

## 用户查询帧与系统规则

独立按 Modbus RTU CRC-16（多项式 `0xA001`，初值 `0xFFFF`，低字节先发送）计算：

| 含义 | 完整帧 | 独立 CRC 核对 |
| --- | --- | --- |
| 站 2，FC03，从 `0x0037` 读 2 个保持寄存器 | `02 03 00 37 00 02 75 F6` | 与计算值一致 |
| 站 1，同上 | `01 03 00 37 00 02 75 C5` | 与计算值一致 |

现有代码与上述帧一致，分层如下：

- **组帧与 CRC、站号、功能码/异常、字节数**：由 Qt `QModbusRtuSerialClient` 负责，本仓库没有自实现 CRC。发送读请求见 `hal/ModbusRtuAdapter.cpp:209-214`（`HoldingRegisters` + `sendReadRequest`）。Qt 6.12 在 `qmodbusrtuserialclient_p.h` 中校验 CRC、用 `canMatchRequestAndResponse()` 匹配站号和功能码，异常功能码（`FC\|0x80`）进入协议错误；FC03 的 PDU 长度按字节计数字段计算，读 2 个寄存器时期望数据 4 字节，整帧 9 字节。
- **应用层请求**：`devices/ModbusDisplacementSensor.cpp:25-32` 与 `experiment/ExperimentRunner.cpp:703-707` 都是从 `0x0037` 读 2 个寄存器，对应查询帧 `ID 03 00 37 00 02 + CRC`。
- **应用层响应**：`ModbusDisplacementSensor.cpp:39,49-54` 再过滤本站号，要求 `addr==0x0037` 且 `values.size()>=2`；高字在前拼成有符号 int32，再 `raw/10000.0` 得到毫米。这与 IO 力通道的 `scale/a/b/c/d` 无关，未混用。
- **置零**（本次未发送）：功能码 0x06，寄存器 `0x0036=1`，见 `ModbusDisplacementSensor.cpp:14-21`。
- **配置校验**：`ethercat/app_config.cpp:264-310`。启用总线时 `port` 不能为空；启用传感器时站号必须是 1..247 且同一 bus 内不重复；`frameGapMs` / `responseTimeoutMs` / `retries` 必须非负。解析后的超时、重试和帧间隔在 `ExperimentRunner.cpp:671-678` 交给适配器。`parity="none"` 不会匹配适配器里的 `"Even"`/`"Odd"`，因此走默认无校验，与 8N1 一致。

核心测试已增加对这些字段的断言，`build-sim` 与 `build-igh` 的 `stiffness_core_tests` 均通过（2026-11-23 20:51 CST）。

## 只读实机查询（未开 EtherCAT、未写零点）

2026-11-23 20:50 CST，同一串口按 38400 8N1 依次查询站 1、站 2，帧间隔 30 ms，超时 200 ms，最多重试 1 次，首次即成功：

- 站 1 请求 `01 03 00 37 00 02 75 C5`  
  响应 `01 03 04 FF FF FF FD 7A 66`（字节数 4，CRC 核验通过）  
  寄存器 `0xFFFF`、`0xFFFD` → raw=`-3` → **`-0.000300 mm`**
- 站 2 请求 `02 03 00 37 00 02 75 F6`  
  响应 `02 03 04 00 00 00 06 49 31`（字节数 4，CRC 核验通过）  
  寄存器 `0x0000`、`0x0006` → raw=`6` → **`0.000600 mm`**

负值说明符号扩展按有符号 int32 处理是对的。上述读数是悬空状态下的一次采样，不是标定结果。

## 已发现、本轮未改的小问题

1. 加载 EtherCAT 配置后，界面串口状态仍显示 `ConfigManager::serialPortConfig().portName` 的默认值 `COM3`（`mainwindow.cpp:795-796`）。该字段不会从 `displacement.buses[].port` 回填。实际打开串口用的是 AppJson 的 `bus.port`，因此只是状态文字误导，不影响这次配置是否生效。
2. `ModbusDisplacementSensor.cpp:48` 注释仍写「addr=0」，实际判断是 `0x0037`。功能按后者。
3. 拼 raw 值时 `(qint32)high<<16` 在高字带符号位时理论上有移位未定义行为；意图是有符号 int32，本次站 1 的 `-3` 已按该语义解出。不宜在本请求里改协议实现。

未推送到 GitHub，也未用 14:33 的 `b2e9af3` 覆盖本机文件。
