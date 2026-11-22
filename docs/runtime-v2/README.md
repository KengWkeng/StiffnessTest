# 双进程首版：离线运行与验收

本目录记录本轮实际实现；`design-v2.md` 是设计目标，**不是所有目标已经完成的证明**。

## 本版可以验证什么

- `ethercat-runtime` 为独立进程，服务内原生周期线程按单调时钟绝对时间唤醒；主线程负责socket、配置和CSV，不依赖Qt事件循环驱动周期。
- Qt端通过 `RuntimeClient` 提交任务级单轴目标，原有窗口布局不变。GUI心跳只在GUI事件循环推进时更新，卡住后不能由辅助线程代续租。
- 本地 `SOCK_SEQPACKET` 固定长度协议、服务会话/控制代次、命令序号、时效校验与独占客户端。
- 固定容量SPSC交接命令、续租、回执和快照；独立停止锁存；普通队列满、回执背压和旧目标拒绝。
- 复用现有非RT `prepareTrajectory()` 和周期 `sampleTrajectory()`，规划类型及位置/速度/加速度/jerk限制从服务JSON读取。
- fake单轴模型定位/减速停止、双路合成raw、后台CSV；失联故障锁存、明确复位、重连不续跑。
- 设备薄继承及PDO编解码契约；未来力反馈算法的固定输入、参考源生命周期及限幅/提交报告接口。未实现力控以显式Unsupported返回，不生成占位运动。

## 不要误读

本轮服务**只接受 `--fake` 和显式fake配置**，没有真实总线启动入口。fake位置/速度是模型状态，CSV的 `hardware_feedback_valid` 始终为false；两路raw也是合成值，不是接入传感器的测量，不能解释成N。

fake示例显式 `requireRealtime=false/fifoPriority=0`，使用普通Linux调度。可在受控目标环境显式配置 `requireRealtime=true` 和有效FIFO优先级进行调度权限试验；mlockall或SCHED_FIFO失败会拒绝就绪，不静默降级。本轮自动测试不声称验证了SCHED_FIFO权限、目标机抖动上界或实际停止距离。模型减速不承诺真实驱动的停止能力，也不宣称具有限jerk的安全停止。

IgH适配独立提供 `prepare/bindPdo/activate/receive/inputState/queueSend/stop/release` 契约、注入式fake测试与官方1.6头的对象编译检查，**尚未接入服务周期**。缺少PDO映射设置、DC、watchdog/SDO配置和实际CiA402输出；owner令牌不是OS线程身份锁，仍要求调用方单owner。`inputState.feedbackValid`只表示本拍接收且WKC完整，不能直接变成应用的实测有效标记；`stop()`去激活不是安全停驱动。真实策略默认关闭，服务只接受fake。细节见 `runtime/docs/IghPort.md`。Qt接线、Modbus更新及其缺口在最终验证记录中单独列出。真实PDO身份/映射、机械换算、看门狗与受载停机策略未完成核验前，不开放硬件动作。本轮未部署到用户电脑。

## Modbus位移更新

仍只有原 `ModbusDisplacementSensor`，复用原设备管理、Qt RTU客户端和轮询队列，不另建总线框架。新读取为功能码03、保持寄存器0x0037、恰好2字，高字在前解释有符号32位，100nm换算为0.0001mm；旧0x0000解析/旧清零帧不保留，清零调用明确拒绝。

沿用原 `serialPort/modbus/displacementSensors` 配置段，补充协议版本、字序、显式启用和样本年龄。未知串口、站号或年龄阈值留null并禁用，不猜测现场地址。默认模板见 `configs/modbus-displacement-unconfigured.json`。同一RTU客户端应用配置的30ms及以上帧间隔，实际线上间隔仍未抓包验证。

位移采集留在非RT Qt owner，绝不进入IgH周期。接收过期、错误、断线/销毁等产生无效快照；原Runner订阅失效，记录前再次读取owner内单调时钟快照，无效为NaN，界面显示“无效 / 未采集”，不沿用旧值或改成0。主机接收时间不等于物理采样时间，不能直接作为力控实时反馈。本轮原HAL的离线禁硬件开关保持关闭，所以不是已验证的串口实采版。

## 构建

需要Linux、C++17、CMake与工程现有Qt6依赖。生产程序不是脚本；Python仅用作进程故障注入测试。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

## 启动两个进程

以下路径为演示用本机目录，必须由当前用户拥有，权限为0700；不在共享目录直接创建socket。

```bash
mkdir -m 700 -p "$HOME/.local/run/stiffness-trial"
./build/runtime/ethercat-runtime --fake runtime/configs/fake.json --socket "$HOME/.local/run/stiffness-trial/runtime.sock"
```

另一个终端启动原程序：

```bash
./build/StiffnessTest --runtime-socket "$HOME/.local/run/stiffness-trial/runtime.sock"
```

通过原文件菜单加载 `configs/TEST_SIMULATION-basic.json` 并选择原连接入口，PREP中使用M1定位/停止。命令位置按界面的mm转换为服务的m。M2、双轴、自动实验、真实设备连接与力控仍不可用。实际允许的规划限值以服务启动时的 `runtime/configs/fake.json` 为准；此文件是隔离的fake测试装配，不应拿来替代用户现场的统一配置。统一现场配置接入属于后续核验项。

GUI不会自动拉起服务，不会在服务失败后回退本地QTimer模拟或串口。故障复位已有客户端API与自动测试；原业务界面尚无独立的远端故障复位动作，首轮只测试正常定位/停止，故障注入使用自动测试。不要把重连当作复位。

服务日志位于socket路径后加 `.csv`，原独立日志窗口可查看文件。时间列明确为 `CLOCK_MONOTONIC` 纳秒，不是北京时间日历时间；由日志消费端关联日历时间时需另记映射。当前CSV为降频遥测，非每拍无丢样示波记录；丢样计数显式记录。

## 线协议

每个包固定96字节，小端，包含magic/version/length/op及十个64位字段。禁止直接发送C++对象内存。

| 字段 | 含义 |
|---|---|
| session | 服务启动随机代次，重启后旧包无效 |
| generation | 当前客户端控制权代次，重连后变化 |
| sequence | 客户端严格递增命令ID；回执沿用此ID |
| stampNs | 同主机CLOCK_MONOTONIC产生时刻；过期或未来值拒绝 |
| progress | Renew中是GUI事件循环进度；状态中是实际服务周期号 |
| a/b | Move中为目标m的double位编码/零基轴号；Reply中为结果码/状态；Status中为状态/原因 |
| c/d/e | 状态或回执的位置m、速度m/s、周期号 |

Renew的期限锚定原始产生时刻，不以到达时刻重新计算满额租约。重复GUI进度不续租。socket写入失败会断开并触发服务侧停止路径，不在RT中等待。

Hello只表示握手，Move的Ok表示RT准入，不是到位；`ReferenceFinished`仅表示fake轨迹参考结束。Stop的Ok表示请求已锁存，停止是否完成必须继续看状态，不能把收到回执解释为实际静止。

## 图示

```mermaid
flowchart TB
    subgraph UI["Qt 进程"]
        WINDOW["原窗口 / ExperimentRunner"]
        CLIENT["RuntimeClient<br/>任务命令与GUI进度"]
        WINDOW --> CLIENT
    end
    subgraph SERVICE["ethercat-runtime 进程"]
        CONTROL["非实时线程<br/>socket · JSON规划准备 · CSV"]
        CHANNEL["预分配SPSC<br/>独立停止锁存"]
        RT["唯一原生周期线程<br/>租约 · 参考采样 · fake执行 · 状态"]
        CONTROL --> CHANNEL --> RT
        RT -->|回执与快照| CONTROL
    end
    CLIENT <-->|本地消息| CONTROL
```
