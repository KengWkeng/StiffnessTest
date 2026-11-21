# 可复用运动模块接口冻结说明（本地，未推送）

依据架构画布《EtherCAT 可复用运动模块架构》v0.3。本目录是通用运动核心，刚度试验是适配案例，不是核心依赖。

## 冻结范围（对方可开始改 experiment / 界面）

公开头文件均在 `motion/include/motion/`，入口为 `motion.h`。

| 头文件 | 用途 |
| --- | --- |
| `units.h` / `types.h` / `result.h` / `cycle.h` | 带单位物理量、标识、周期上下文 |
| `reference.h` / `reference_source.h` / `csp.h` / `planner.h` | CSP 位置参考、速度代理（不是 CSV）、梯形 / S 型规划 |
| `command.h` / `ipc.h` / `client.h` / `motion_service.h` | 命令生命周期、有界队列、保护停止锁存、序号锁快照、MotionClient |
| `capabilities.h` / `axis.h` / `constraints.h` / `safety.h` / `runtime.h` | 能力 / Profile / 机构映射、轴组共同约束、同周期安全裁决、运行时契约 |
| `stiffness_adapt.h` | 刚度门面：`StartBalance`、`StartSynchronousLoading`、阶段与平衡质量；s、b 坐标 |

试验与 UI 应通过 `MotionClient` 与 `StiffnessFacade` 接入，不要再让界面绕过执行器写设备或直接依赖周期对象。

历史冻结后的本工作树已完成根 CMake / 配置 / Runner 薄接线；当前以 `docs/validation-round3/` 为缺陷修复证据，不再等待旧冻结许可。`devices/IMotor.h` 未替换为真实执行器。

## 明确未做 / 不承诺

- 未链接 IgH，未操作硬件，未推送，未开 PR，未改 master。
- 真实 EtherCAT 主站适配、共享内存线协议、以及完整刚度力反馈控制律均未实现。本模块**不选定**控制律公式，也**不代填**未验证的平衡阈值、周期指标或 1 ms 承诺。
- S 型规划器首版只支持 rest-to-rest（分段恒定 jerk）。非零边界速度请用梯形，或等待后续扩展；不会偷偷放宽限值。
- 软件停止、Quick Stop、断使能都不是硬件 STO / 急停，也不是认证安全功能。
- 不绑定力川或任何厂商产品码；首批非 402 从站类型为空集。不引入手轮。
- 力 / 位移仍在非实时采集线程，经快照进入参考源。位移协议假设 H1–H4 仍开放。

## 构建与测试

在 `motion/` 下执行 `make test`（g++，C++17，不依赖 Qt / IgH）。根工程 CMake 已纳入同一 `motion_core`，没有复制第二套算法。

## 坐标提醒

`s = (qL+qR)/2` 是平均单侧进给，夹口总闭合量为 `2s`。阶段 B 保留平衡偏置，不强制两轴绝对位置相等。几何同步不保证力差恒零。

## 第三轮有界接收补充契约（相对493180b）

- `MotionClient::submit` 成功仅代表入有界队列，不能据此报告Accepted。`MotionService::ingestAtDeadline` 返回汇总结果；每个已消费信封另有 `CommandReceipt`，调用者必须用 `takeReceipt` 排空确认。回执的state是该次接收/控制结果，不代替后续命令表查询。
- 队列、表、回执均固定32项；每轮最多8个就绪信封。预演普通就绪批，任一失败则整批普通命令不入表，逐条给出拒绝回执；控制命令独立处理，新普通批先接收再处理同批取消。它不是跨轮/任意数量信封事务；应用双轴组只占单个信封。
- 回执不覆盖，容量不足时保留原队列，不弹出后丢弃；超期处理和独立保护停止锁存仍先执行。表内终态墓碑不静默回收或覆盖，保留同epoch重复ID拒绝语义。
- `rotateTerminalSession` 仅在队列空、回执已取走、表全部终态时清表并递增epoch；epoch耗尽拒绝。新会话需新client，旧client的普通/取消命令明确拒绝；轮换不保留旧epoch的表查询、事件历史。原低层 `bumpEpoch` 不是表容量恢复接口。
- 历史事件环原有的满环覆盖最旧事件策略未改；它不是接收回执，不能当作不丢消息凭据。接收回执和表容量不靠事件环恢复。
- 所有上述队列/表/回执操作要求外部串行owner；本轮解决的是单owner下入队与表容量检查分离，不宣称实现了跨线程/进程的无锁IPC、并发生产者竞争安全或实时IgH执行器。实际跨线程传输仍缺。
- `injectTransitionFailureForTest` 默认计数0，只用于离线错误分支回归，在变更状态之前拒绝，不注入成功反馈或硬件权限。
