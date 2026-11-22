# IgH 端口适配（IghPort）

本切片只实现可复用的 IgH 主站生命周期适配，不接通真实总线，不自动写 CiA402 控制字，也不把软件停止写成硬件安全停止。

## 范围与基线

- 源提交：`2b94ffb54bad638697fab467357cdf5687fc13a3`
- 工作树：`/workspace/StiffnessTest-igh-port-v2`，分支 `igh-port-v2`
- 新增文件：
  - `runtime/include/bench/IghPort.h`
  - `runtime/src/IghPort.cpp`
  - `runtime/tests/test_igh_port.cpp`
  - `runtime/tests/compile_native_ecrt.sh`
  - `runtime/tests/CMakeLists.igh-port.snippet.cmake`
  - 本说明
- 不修改负责人的 `Runtime` / 协议 / Qt / CMake，也不改本树根 `CMakeLists.txt`

## 调用顺序

```mermaid
flowchart TD
    idle[Idle 空闲] --> prepare[prepare 非周期]
    prepare -->|非法配置 / 身份失败 / 策略拒绝 / API不完整| rollback[回滚并释放到 Idle]
    prepare --> prepared[Prepared]
    prepared --> bind[bindPdo 非周期]
    bind -->|越界或不匹配| prepared
    bind --> bound[Bound]
    bound --> activate[activate 非周期]
    activate -->|激活失败或域大小复核失败| rollback
    activate --> active[Active]
    active --> receive[receive 周期]
    receive --> input[inputState 周期]
    input --> encode[调用方编解码过程映像]
    encode --> send[queueSend 周期]
    send --> receive
    active --> stop[stop 非周期]
    stop --> stopped[Stopped 仅去激活]
    stopped --> release[release 非周期]
    prepared --> stop
    bound --> stop
    stop -->|尚未激活| idle
    stopped --> release
    release --> idle
    rollback --> idle
```

唯一 owner 在 `prepare` 时绑定。之后所有会改变端口状态或接触过程数据的调用都必须携带同一 `IghOwner`。周期路径只比较该令牌，不引入系统调用。

## 双真实策略

`IghRealAccessPolicy` 默认关闭：

- `hardwareAccessEnabled = false`
- `ighMasterAccessEnabled = false`
- `reservedFlags` 必须为 0，否则视为未知策略并拒绝

仅当后端为 `RealIgh` 且两项策略同时为真时，才允许走向真实主站入口。`FakeInjected` 只使用调用方注入的函数表，不链接、不调用真实 IgH 库。未指明后端必须拒绝，不得猜测。

## 配置与 PDO 校验

- 从站 `vendor`、`product` 不得为 0；修订号必须 `hasRevision = true`，并由 `verifySlaveIdentity` 核对，缺失钩子或核对失败即拒绝。
- PDO 项必须给出非 0 索引、非 0 位宽、期望字节偏移和 0–7 的 bit 位；主站返回值必须与期望一致。
- 域大小只能在 `activate` 之后取得，激活成功后立即复核：所有绑定的占用区间必须落在实际域内，否则去激活并回滚到 Idle。
- 未知配置、未知 PDO、未知策略一律拒绝。

## 反馈语义

`inputState()` 只有在本周期 `receive()` 成功，并且域工作计数为 Complete（值为 2，对应 `EC_WC_COMPLETE`）时，才把 `feedbackValid` 置真。激活后的零填充缓冲、尚未接收的过程映像，或命令刚写入的输出映像，都不能当作实测反馈。

## 停止语义

`stop()` 成功时返回 `StopIssued`，不是普通 `Ok`。它只停止周期收发并在激活态调用去激活，**不写控制字，不断使能，也不表示驱动或机构已经安全停住**。激活态必须先 `stop` 再 `release`。空闲态 `release` 幂等。析构只释放资源，同样不声称安全停止。

## 与现有 Runtime 的衔接片段

当前负责人树中的 `IghPort.cpp` 仍是私有编译 stub：`prepare(unsigned)` 会直接请求主站，且 `activate()` 恒为 false。本接口不保留这个不安全重载。建议在非周期启动路径接入，由 Runtime 周期线程独占 owner：

```cpp
bench::IghPort port;
bench::IghOwner owner{session};
bench::IghPrepareConfig cfg{};
cfg.backend = bench::IghBackend::FakeInjected; // RealIgh 仅当双策略均为 true
cfg.slaveCount = 1;
cfg.slaves[0].vendor = /* 来自已校验配置，禁止填猜测值 */;
cfg.slaves[0].product = /* ... */;
cfg.slaves[0].revision = /* ... */;
cfg.slaves[0].hasRevision = true;
if (port.prepare(owner, cfg, fakeOrNativeApi) != bench::IghStatus::Ok)
    return;
if (port.bindPdo(owner, entries, n) != bench::IghStatus::Ok)
    return;
if (port.activate(owner) != bench::IghStatus::Ok)
    return;

// 周期 owner 线程：
port.receive(owner);
bench::IghInputFrame frame{};
if (port.inputState(owner, frame) != bench::IghStatus::Ok || !frame.feedbackValid) {
    // 反馈无效：不得把 0 或命令回显当实测
}
// 设备 decodeInputs / encodeOutputs，IghPort 不自动写控制字
port.queueSend(owner);

port.stop(owner);    // 得到 StopIssued，不是安全停止成功
port.release(owner);
```

`cycleReceive` / `cycleSend` 是 `receive` / `queueSend` 的别名，便于对照原 stub 命名。

## 真实 ecrt.h 编译（只编译，不链接、不运行真实后端）

头文件来源（官方 IgH 用户态接口，三份校验和相同）：

- `/workspace/rk3562-rt/ethercat/include/ecrt.h`（优先：IgH 源码树，ECRT 1.6）
- `/workspace/rk3562-rt/rootfs/usr/include/ecrt.h`
- `/workspace/rk3568-k1-rt/rootfs/usr/include/ecrt.h`

SHA-256：`279bc259b9b5b55a47d95a17ae635a7c5f59a888519bd34149893ce354122304`

独立编译命令见 `runtime/tests/compile_native_ecrt.sh`。该命令只生成目标文件，不链接 `libethercat`，不打开主站。

fake 测试编译运行（不定义 `BENCH_IGH_PROVIDE_NATIVE`，因此不引用 `ecrt_*` 符号）：

```bash
g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror \
    -I runtime/include \
    runtime/src/IghPort.cpp runtime/tests/test_igh_port.cpp \
    -o /tmp/test_igh_port
/tmp/test_igh_port
```

## CMake 接入片段

见 `runtime/tests/CMakeLists.igh-port.snippet.cmake`。把它合并进负责人现有的 `runtime/CMakeLists.txt` 即可：给现有 `bench_igh_compilecheck` 增加 `BENCH_IGH_PROVIDE_NATIVE`，并增加不链接真实库的 fake 测试目标。不要在接入前改本切片范围外的 CMake。

## 明确缺口

- 未实现完整 PDO 映射（Sync Manager 分配、`ecrt_slave_config_pdos`）。
- 未配置或验证驱动看门狗（`ecrt_slave_config_watchdog`）。
- 未接入分布式时钟、SDO 预配置、从站扫描重试。
- 未写 CiA402 状态机或控制字，不自动使能。
- 未访问真实网卡 / 主站设备，未在实时内核上测周期抖动。
- `stop()` 不能替代驱动看门狗、STO 或硬件保护。
- 本端口不解释过程数据物理含义；设备编解码仍由 `Devices.h` 一侧负责。
