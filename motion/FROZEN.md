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

旧 `devices/IMotor.h` 与根目录 `CMakeLists.txt`、`config.json` **尚未改**，按约定等本次冻结确认后再共同修改交界文件。

## 明确未做 / 不承诺

- 未链接 IgH，未操作硬件，未推送，未开 PR，未改 master。
- 真实 EtherCAT 主站适配、共享内存线协议、以及完整刚度力反馈控制律均未实现。本模块**不选定**控制律公式，也**不代填**未验证的平衡阈值、周期指标或 1 ms 承诺。
- S 型规划器首版只支持 rest-to-rest（分段恒定 jerk）。非零边界速度请用梯形，或等待后续扩展；不会偷偷放宽限值。
- 软件停止、Quick Stop、断使能都不是硬件 STO / 急停，也不是认证安全功能。
- 不绑定力川或任何厂商产品码；首批非 402 从站类型为空集。不引入手轮。
- 力 / 位移仍在非实时采集线程，经快照进入参考源。位移协议假设 H1–H4 仍开放。

## 构建与测试

在 `motion/` 下执行 `make test`（g++，C++17，不依赖 Qt / IgH）。根工程 CMake 暂不纳入，以免未冻结就改交界文件。

## 坐标提醒

`s = (qL+qR)/2` 是平均单侧进给，夹口总闭合量为 `2s`。阶段 B 保留平衡偏置，不强制两轴绝对位置相等。几何同步不保证力差恒零。
