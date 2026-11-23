# EtherCAT CSP 首版：构建、配置、使用

这是刚度试验程序接 IgH CiA402 CSP、AE0830 两路力和 Modbus 位移的第一版。云端没有现场主站，也没有伺服、IO 和位移计。下面的结果只说明代码能编过、核心逻辑测试能过。不能把它当成现场可用，也不能当成实时指标已经测过。

## 构建

依赖：Qt 6（本机是 6.4.2）、CMake、C++17。默认不链接 `libethercat`。

```bash
cmake -S . -B build
cmake --build build -j --target StiffnessTest stiffness_core_tests
./build/stiffness_core_tests
```

本环境实际命令和结果：

- `cmake -S /workspace -B /tmp/stiff-build && cmake --build /tmp/stiff-build -j --target StiffnessTest stiffness_core_tests`：通过。
- `/tmp/stiff-build/stiffness_core_tests`：打印 `core tests passed`，退出码 0。
- 安装 `libclang-rt-18-dev` 后，用 Clang 18 加 `-fsanitize=thread` 配置 `/tmp/stiff-tsan` 并运行同一测试：`core tests passed`，退出码 0，没有 TSan 报告。
- `QT_QPA_PLATFORM=offscreen timeout 3 /tmp/stiff-build/StiffnessTest`：进程保持到超时，退出码 124。只说明窗口能起来，没有操作界面，也没有接硬件。

真实 IgH 路径单独编译，不进默认程序：

```bash
c++ -std=c++17 -Wall -DSTIFFNESS_HAVE_IGH -I. -I/path/to/ethercat/include \
  $(pkg-config --cflags Qt6Core) -c ethercat/igh_session.cpp -o /tmp/igh_session_check.o
```

本环境用 IgH `stable-1.6` 的 `ecrt.h`（`/tmp/igh/ecrt.h`）编译成功，目标文件含 `ecrt_master_slave_config`、`ecrt_slave_config_pdos`、`ecrt_master_sdo_download` 等未定义符号。系统没有 `libethercat`，所以没有链接，更没有跑主站。要链进程序：

```bash
cmake -S . -B build-igh -DSTIFFNESS_IGH=ON -DIGH_INCLUDE_DIR=/usr/include
cmake --build build-igh --target StiffnessTest
```

这要求本机已有 IgH 1.6 头文件和 `libethercat`。没定义 `STIFFNESS_HAVE_IGH` 时，周期线程走模拟域，日志写「模拟域：未链接 IgH，不是现场硬件」。模拟域不生成力值，也不表示伺服在动。

## 配置

模板是 `config.ethercat.json`。`version` 必须是 1。模板里设备全部 `enabled: false`，别名、速度、加速度、跃度和 DC 都是 null。已知伺服身份预填为厂商 `0x766`、产品 `0x402`、修订 `0x204`；IO 预填厂商 `0xB95`、产品 `0`、修订 `0x01010116`、模块 `0x04110830`、槽 0。这些只是身份，不是已经核对过的运动参数。

启用前必须自己填：

- 每个要启用的轴和 IO：非零且互不相同的 `alias`。相对位置固定为 0，程序不写 EEPROM，也不改用绝对站址。
- 轴：完整身份、有限正数 `maxSpeed` 和 `maxAccel`。`s_curve` 还要有限正数 `maxJerk`。`dc` 为 null 时不能运行使能。
- `countsPerUnit` 为 null 时可以做计数调试，不能按毫米下发。
- IO：`vendorId`、`productCode`、`revision`、`moduleIdent` 都不能为 null。产品码 0 是合法值。两路力默认 `scale=1,a=0,b=0,c=1,d=0`，这时 y 等于原始计数，不是已经标定的牛。
- 位移：某条总线 `enabled` 时要有串口。启用的传感器站号在该总线内唯一，范围 1..247。波特率默认 38400 8N1，帧间隔 30 ms。

`enabled: true` 只表示这次会话要登记这台设备。它不会在连接、重连或复位时自动使能或运动。点移动或回零才会先发运行使能，再发目标。停机按钮只取消使能，不回零，也不是安全停止。设备没有 STO，软限位和超力没有实现。

单轴、只开 IO、只开位移、全部关闭都可以启动。双轴命令在任一轴没登记时整条拒绝。某台启用的从站不在线上或身份不符时，只记录日志，不放进过程数据域；PDO 偏移如果不是 8 字节 RPDO / 22 字节 TPDO，或 IO 不是 48 字节布局，则放弃这次主站，不会按现场默认的 13/23 字节继续。

改配置后要停掉再启动，程序不会热重载。

## 使用

用这份 JSON 启动后点连接。界面几何、曲线和原有操作位置不动。力显示用校准后的 y，不再标成 N。位置框只显示数值：配了 `countsPerUnit` 时是毫米，没配时是计数。诊断写在普通日志，不往界面加原始值、电压电流或实时状态。CSV 仍保留 F/D 列，并在后面追加 `F1_raw,F1_x,F1_y,F2_raw,F2_x,F2_y`。

位移读保持寄存器 `0x0037` 起两个字，大端 int32，毫米按 raw/10000 换算。清零写 `0x0036=1`。每条启用的串口有自己的线程，Modbus 对象在该线程里创建。

自定义轨迹在周期线程启动前调用 `EthercatCycle::setCustomLaw`。未切到自定义律时用配置里的 `none`、`trapezoidal` 或 `s_curve`。自定义律生效时默认规划器不改目标，速度和加速度限制仍然生效，S 形再加上跃度限制。两轴同一拍收下命令，不表示同时到位。

## 硬件待验

这些都还没有在现场做：

- `0x60BC` 是否可映射、是不是 32 位。TPDO 22 字节只在它成立时成立。
- 重映射后的伺服 PDO 是否真是截图的 8/22 字节，而不是默认 13/23 字节。
- `0x6061` 读回是否为 CSP 8。`0x6060` 写入在进入实时调度之前，本仓库没有对实机执行。
- DC 是否真的同步。配置里的 `dc` 还是 null。
- 别名要人工写好。程序不写 EEPROM。
- `countsPerUnit`、方向、位移串口和站号。
- 力多项式不是牛。不要改现场 `0x8010`，通道 0/1 的 Max 仍是 10000。
- 循环周期、FIFO 优先级和实时延迟都没有测量。权限不够时只交换数据，不开放运行使能。
- 工作计数不完整时保持上一拍输出，不把缺帧当成新的反馈，也不额外做安全关断。
