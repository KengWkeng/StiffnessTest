# EtherCAT 重构实施状态（2026-11-23）

- 时间：2026-11-23，Asia/Shanghai（UTC+8，CST）
- 工作树：`/home/liumj/projects/StiffnessTest-ethercat-first`
- 本文前半为**实施后状态**；文末保留 12:47 的分析原稿，仅作历史对照，其中“本轮不改源码”等语句已过期。

## 2026-11-23 14:30 CST 增量（t26u 布局与发布）

准备页 `prepZeroGroup` 与手动页 `manualCalibGroup` 的标题改为「硬件调试」，内部改为 `QGridLayout` 上下两行、每行三个按钮（使能全部电机 / 取消使能全部电机 / 解除快停；设置零点 / 力传感器置零 / 位移传感器清零）。用 `rowStretch` 把按钮靠上，避免落在大块空白中间。离线 GUI 测试增加两页标题和网格行列断言，以及窄窗/宽窗、100%/125%/150% 字号的 offscreen 截图检查。

用户试用反馈「现在这一版本基本可用」已记入 `README.md` 与 `docs/HOST_TEST.md`，不据此宣称使能、运动、快停已全部验证。配置模板中的 `logDir` 改为相对路径 `logs/sessions`。仓库说明以根目录 `README.md` 为准；`docs/history/` 为过期材料。

## 2026-11-23 14:13 CST 增量（t22u–t25u）


覆盖此前“忙碌时禁用连接按钮”的建议。`connectButton` 始终 `setEnabled(true)`：Idle 点连接，Connecting 点取消（取消令牌贯穿 request/config/activate/等待 OP/重试），Connected 点断开，Disconnecting 再点幂等，不第二次 `request_master`。GUI 事件循环不被 `initialize`/`stopJoin` 阻塞；`requestStop` 只置取消标志，join 等到周期线程发出 STOPPED/FAILED 之后，并有 15 秒清理超时兜底。只有 `loadConfigButton` 在连接/运行/清理时禁用，彻底 Idle 后恢复。`applyModeGuard`/`onStateChanged` 不再把连接按钮变灰。

「使能全部电机」「取消使能全部电机」放在「设置零点」同一行（准备页与手动页）。状态灯只按 PDO `0x6041` 显示状态量：到位、驱动快停、运行中、故障、使能、已接通、软件快停锁存；快停判定为状态 `(sw & 0x006F)==0x0007`，不是单独 bit5；反馈无效显示未知。命令掩码会丢掉未配置轴，不再因为掩码 `0x3` 整单拒绝。周期快照改为成员槽函数连接，不再用 `Qt::UniqueConnection` + lambda（后者根本连不上，这也是此前状态灯全灰的原因）。首次等待 OP 超时不再把 phase 设为 FAILED，以免 GUI 打断进程内重试。

测试：

- `stiffness_gui_tests`（offscreen，模拟域）覆盖按钮生命周期、实际点击、连点幂等、加载配置禁用/恢复、同一 MainWindow 循环、按钮位置与可点性。
- `stiffness_gui_igh_tests`（offscreen，真实 IgH，只读配置，未使能未运动）于 14:13:15–14:13:21 CST 通过：连接进入 OP、断开幂等并释放主站、连接中取消、同一窗口再连再断，结束后主站 Idle、从站 PREOP。

尚未由你手测：可见窗口中的使能、运动、快停。伺服偶发 PREOP 而 IO 已 OP 的根因仍未完全定位。

## 已完成的代码改动

- 电机和力采集改为 EtherCAT 主路径；源码树删除 `devices/ModbusMotor.*`、`devices/ModbusLoadCell.*`（备份在项目外，见下）。位移仍为 Modbus RTU。
- 连接/断开可重复：同一 `EthercatCycle` 为唯一会话所有者，`stopJoin` 后可再次 `start`；进程退出时先 `ecrt_master_deactivate` 再 `ecrt_release_master`。跨进程重连做一次应用内重试，不以重启 IgH 服务为默认手段。
- 主界面将操作分开：「连接设备」按钮始终可点（连接 / 取消 / 断开 / 正在断开）；「使能全部电机 / 取消使能全部电机 / 解除快停」与「设置零点」等放在「硬件调试」分组（上下两行），走 CiA402（运行使能 / Shutdown `0x0006`）；「急停」保持独立，为快停（PDO 锁存 `0x0002`，并并行发起邮箱 SDO 写 `0x6040`）。解除快停后对齐实际位置，**不会自动再使能**。快停不是 STO，邮箱 SDO 也不能保证硬实时。
- 状态灯只显示状态量，按 PDO `0x6041`：到位 / 驱动快停 / 运行中 / 故障 / 使能（Operation Enabled）/ 已接通 / 软件快停锁存。位置等数值仍在原数据显示区。
- 设零信号已接到协调器；手动/自动页以总线已连接为进入条件，不再要求必须先回零；关窗口不再暗含运动。到位使用窗口+连续周期，而不是假标志。
- `allowMotion` 只门控使能，不阻挡取消使能或快停。运动命令必须先显式使能，不会暗含 `CMD_ENABLE`。
- `0x6061` 仅在从站进入 OP 后读取；本机探测已读到 CSP=8、SDO `rc=0`。
- 未改写 `0x605A` / `0x6085`。现场只读确认：`0x605A=2`（快停斜坡后进入 Switch On Disabled），`0x6085=100000`。安全限位/超力仍只留空接口。设备无 STO。
- 会话日志默认目录为绝对路径 `/home/liumj/projects/StiffnessTest-ethercat-first/logs/sessions`，也可用 `STIFFNESS_LOG_DIR`。`main` 在析构之后才关闭日志。

## 唯一推荐入口

```bash
/home/liumj/projects/StiffnessTest-ethercat-first/scripts/run-stiffness.sh
```

程序不自动加载配置、不自动连接、不自动使能。然后在界面加载配置再连接。

| 用途 | 配置 |
|---|---|
| 连接、读数，并允许你手动点使能（运动测试由你执行） | `/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-enabled.json` |
| 只连接读数，拒绝使能 | `/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-readonly.json` |
| 离线界面冒烟（不申请主站） | `/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.offline.json` |

日志：`/home/liumj/projects/StiffnessTest-ethercat-first/logs/sessions/`（文件名 `stiffness-YYYYMMDD-HHMMSSmmm.log`，时间为 CST）。

## 编译与测试（本轮已跑）

- `build-sim`（`STIFFNESS_IGH=OFF`）与 `build-igh`（`STIFFNESS_IGH=ON`）均编译通过。
- `stiffness_core_tests`、`stiffness_session_tests`（模拟，不申请真实主站）在两棵构建树中均通过。
- 本轮未跑 ThreadSanitizer。
- 非运动实机探测（`stiffness_hw_nonmotion` + `config.ethercat.hardware-readonly.json`，未使能、未运动）：
  - 2026-11-23 13:39:21 与 13:39:29 CST：连续两次独立进程都进入 OP，读到编码器 `actual0=1175492` 与 IO 通道 0/1，退出后主站回到 Idle。
  - 2026-11-23 13:40:32 与 13:40:37 CST：复查同样成功（退出码 0）。第二次从激活到 OP 仍可能需要约 2–4.5 秒，不再出现此前 12:38 那种卡在 PREOP、WKC=0 直至失败的情况。
  - 进入 OP 后 `0x6061` 读数为 8（`rc=0`）。OP 后偶发 WKC 不完整（约 0.5–1%）仍存在，不能当成实时指标已达标。
- **同进程 GUI 连接/断开/取消/重连**已在 offscreen 真实 IgH 路径通过（见上文 14:13 CST），不是只跑了后台 session 测试。
- **仍未做**：可见窗口里由你手测使能、运动、快停斜坡；写 `0x605A`/`0x6085`；重启 IgH 或网卡。

## 删除与保留（简明）

删除（源码树不再保留同名副本）：

- `devices/ModbusMotor.cpp` / `.h`、`devices/ModbusLoadCell.cpp` / `.h`：旧设备路径，避免干扰现行阅读与初始化。
- `ConfigManager` 中的 `MotorConfig` / `LoadCellConfig` 及以它们为准的速度、报警默认值；报警标签改为「未配置（接口预留）」，不再显示旧的 9800 N。
- 不再调用的 `buildPollingList` / `startPolling`（它们仍按旧 PA 寄存器组轮询电机和力传感器）。
- 不再作为运行入口的旧 JSON，已移到 `docs/history/` 并标明过期。

项目外备份：`/home/liumj/projects/backups/stiffness-legacy-modbus-motor-loadcell-20261123.tar.gz`。

保留：

- EtherCAT 周期、CiA402 CSP、AE0830 力采集、轨迹规划、会话日志、界面与实验流程。
- Modbus 位移传感器、`ModbusRtuAdapter`、位移用的串口/Modbus 配置结构。
- 空的安全/限位接口、自定义控制律接口。
- 用户日志、手册、外部资料；构建目录 `build-sim` / `build-igh` 未当作源码清理。

## 你来测试时请注意

1. 先关闭已打开的 `StiffnessTest`，避免占用 `/dev/EtherCAT0`。
2. 用上面的脚本启动，先加载只读配置做连接和读数；要试使能时再改用 `hardware-enabled.json`。
3. 急停是快停，不是 STO，也不是断开总线。解除快停后需再次点使能。
4. 当前轴单位是编码器计数，`countsPerUnit` 未填，界面数值不要当成毫米。
5. 使能、运动、快停斜坡请你自己测；本轮实现没有自动使能或移动电机。

---

# 附件：实施前分析原稿（2026-11-23 12:47 CST，已过期）

下列正文是重构前的问题分析，行号和“不要大重构”等结论以实施状态为准。

# StiffnessTest EtherCAT 首版改进方案

- 文档性质：问题分析与改进方案，本轮**不改源码、不改配置、不改启动脚本、不改日志文件、不修实现、不启动硬件测试**。
- 对应需求：用户于 2026-11-23 12:47（北京时间，CST / Asia/Shanghai）提出四项：IgH 申请/释放生命周期、「使能 / 急停」在当前工作状态下能否验证、主页状态机能否跑通、旧代码哪些可精简。
- 调查对象：本机目录 `/home/liumj/projects/StiffnessTest-ethercat-first`（用户本机最新工作树，不是 GitHub PR #3）。
- 调查时刻：2026-11-23 12:48–12:53 CST。现场只读：无 `StiffnessTest` 进程，`/dev/EtherCAT0` 空闲，IgH `Master Phase: Idle`，两台从站均为 PREOP（伺服别名 1、IO 别名 0）。
- 证据原则：已确认缺陷必须落到文件行号或会话日志时间；未复现的只标为假设。源码审查和离线测试**不等于**硬件已验证。用户硬件悬空不是本轮自动运动的授权。
- 时区：下文日志时间均为 CST（UTC+8）。路径一律写本机绝对路径。

---

## 0. 源码快照与运行证据

源文件 mtime 均停留在 2026-11-22 20:15–20:53 CST，与当日硬件连接补丁一致；本次调查未见用户改过源码或推荐配置。

| 文件 | mtime (CST) | sha256 前 16 位 |
|---|---|---|
| `ethercat/igh_session.cpp` | 2026-11-22 20:51:52 | `945957e627fd6efe` |
| `ethercat/EthercatCycle.cpp` | 2026-11-22 20:49:06 | `d7ef2507fe3460c3` |
| `ethercat/cycle_core.cpp` | 2026-11-22 20:15:25 | `f09f2f814b36cfd8` |
| `ethercat/session_log.cpp` | 2026-11-22 20:48:25 | `7f519d22b6e3e990` |
| `experiment/ExperimentRunner.cpp` | 2026-11-22 20:49:50 | `776df8ab5698b3f1` |
| `experiment/MotorCoordinator.cpp` | 2026-11-22 20:15:25 | `8e2e2404585a8bd6` |
| `devices/EthercatAxis.cpp` | 2026-11-22 20:49:32 | `50e2fe0baaab5e3b` |
| `mainwindow.cpp` | 2026-11-22 20:49:50 | `d1e562f0e5121844` |
| `main.cpp` | 2026-11-22 20:50:27 | `3a387d6d83ecc3fc` |
| `config/config.ethercat.hardware-enabled.json` | 2026-11-22 20:50:27 | `569af2e214baf42f` |
| `scripts/run-stiffness.sh` | 2026-11-22 20:50:27 | `fa33244e71374250` |

用户实际会话日志不在项目 `logs/sessions/`（该目录为空），而在启动时的当前工作目录下：

- `/home/liumj/projects/StiffnessTest-ethercat-first/build-igh/logs/sessions/stiffness-20261123-123233757.log`
- `/home/liumj/projects/StiffnessTest-ethercat-first/build-igh/logs/sessions/stiffness-20261123-123551831.log`
- `/home/liumj/projects/StiffnessTest-ethercat-first/build-igh/logs/sessions/stiffness-20261123-123823842.log`

原因：`main.cpp:19` 在加载配置前就调用 `session_log_start(nullptr, …)`，目录取 `STIFFNESS_LOG_DIR` 或相对路径 `logs/sessions`。推荐脚本会设置绝对 `STIFFNESS_LOG_DIR`，但从 `build-igh` 直接启动二进制时，日志落在 `build-igh/logs/sessions/`。配置里的 `logDir` 因会话已启动而被忽略（`ExperimentRunner.cpp:89-93` 只补记「使用配置」）。

本轮**没有**重跑核心测试或任何会申请真实主站的程序。

---

## A. IgH 申请与释放的生命周期

### A.1 实际拥有权（从按钮到主站）

```text
[连接设备] MainWindow::onConnectDevice        mainwindow.cpp:813-838
        │  若 m_connected==true → 弹「设备已连接」并返回（无断开入口）
        │  调用 runner.initialize(adapter)，GUI 线程同步等待
        ▼
ExperimentRunner::initialize                  ExperimentRunner.cpp:67-205
        │  需要 EtherCAT 时 new EthercatCycle(this)（不检查旧对象）
        │  若会话日志已启动则不再按配置 logDir 重建
        │  cycle->start(app) + waitForPhase(8000)  ← 最长达 8 s，阻塞 UI
        │  失败：stopJoin，设 m_initError，return false（m_cycle 指针仍保留）
        │  成功：创建 EthercatAxis / EthercatLoadCell，setState(Prep)
        ▼
EthercatCycle::start / threadMain             EthercatCycle.cpp:63-72, 129+
        │  若 m_thread.joinable() 则 start 直接 return false
        │  周期线程调用 igh_session_main
        ▼
igh_session_main                              igh_session.cpp:202 起
        │  ecrt_request_master(index)
        │  定位从站、排队 0x6060、登记 PDO/DC、activate、周期 receive/process/send
        │  5 s 内登记从站未全部 OP → 记失败、break、函数末尾 ecrt_release_master
        ▼
正常退出：MainWindow::closeEvent               mainwindow.cpp:158-177
        │  Prep 态：不调用 emergencyStop，只 stopPolling + adapter.disconnectDevice
        │  不调用 cycle->stopJoin，也不释放主站
        ▼
a.exec() 返回后 main.cpp:32 session_log_close()   ← 日志已写「会话结束，释放资源」
        ▼
栈上析构 MainWindow / ExperimentRunner
        ExperimentRunner::~ 才 stopJoin        ExperimentRunner.cpp:47-49
        周期线程退出后 igh_session_main 末尾    igh_session.cpp:768
        才 ecrt_release_master
```

没有单独的 Session / MasterOwner 对象。申请在周期线程，释放也在周期线程退出路径；UI 层只有单向的「连接成功」标志 `MainWindow::m_connected`，没有对称的 disconnect / reconnect。

### A.2 连接、断开、重试的实际行为

| 场景 | 代码行为 | 本机日志 / 现场证据 | 结论 |
|---|---|---|---|
| 首次连接（主站空闲） | request → 定位 → activate → 等 OP | 12:35:51 会话：12:36:03.554 申请成功，12:36:05.309 进入 OP，AL 路径 0x02→0x01→0x02→0x04→0x08 | **已确认：空闲主站上第一次可以成功** |
| 同进程再点「连接设备」 | `m_connected` 为真则直接提示「设备已连接」 | 界面逻辑 `mainwindow.cpp:815-817`；该会话 Mode 始终是「准备」，没有第二次 initialize | **已确认代码缺陷：同进程不能断开再连** |
| 同进程连接失败后再点 | `m_connected` 仍为 false，会再次 `new EthercatCycle`，旧对象不 delete | 12:32:45 申请失败后 12:32:50 结束进程，没有同进程重试日志 | **已确认代码缺陷（泄漏 / 非幂等）；同进程重试未用日志复现** |
| 新进程连接，但主站被占用 | `ecrt_request_master` 失败 | 12:32:45.794「无法申请 IgH 主站 index=0（可能已被其他进程占用）」；当时 monotonic 时钟约 1.01×10^14 ns，与 12:35 会话（约 4.9×10^10 ns）不连续，中间应有重启 | **已确认：占用会导致第二次失败，但这是占用，不是释放逻辑本身** |
| 成功会话结束后再开新进程连接 | 能申请到主站，但从站不离开 PREOP，5 s 超时释放 | 12:38:05.886 上一会话结束；12:38:23.842 新进程；12:38:38.460 再次申请成功；12:38:43.705「5s timeout not OP wc=0 al=2/ffff/2」（轴 1 未启用，0xffff 为占位） | **已确认现象：成功一次后，约 18 s 后再连接未能进 OP**。根因见 A.3，尚未闭合 |
| 关闭窗口 / 正常退出 | closeEvent 不 stopJoin；先 `session_log_close` 再析构释放主站 | 两份成功/失败会话都先出现「会话结束，释放资源」，距进程真正退出还有一段时间（12:38 失败会话 12:38:43.705 报错，12:38:53.321 才记结束） | **已确认：日志结束不等于主站已释放** |
| 激活失败 / OP 超时 | 周期线程 release 并设 FAILED；initialize 会 stopJoin | 12:38 会话符合此路径 | 失败路径会释放主站；**调查结束时 Master 已 Idle**，说明最终内核侧已收回 |
| 部分从站缺席 | 未登记的轴 AL 记为 0xffff；已登记从站必须全部 OP，否则整次失败 | 12:38 的 `al=2/ffff/2`：轴 1 禁用，伺服和 IO 均停在 PREOP | **已确认：一登记从站不进 OP，整次连接失败**（当前设计如此） |
| 重载配置 | 连接后仍可点「加载配置」，不停止周期、不重置 `m_connected` | 无「连上后再换配置再连」的日志 | **已确认代码允许热换配置文本，但不会作用于已运行的 session** |
| 线程 start-stop-restart | `start()` 在 joinable 时失败；`stopJoin` 置 `m_run=false` 再 join | 无同进程 restart 日志 | 接口存在，但上层没有把 stopJoin + 重置 epoch/指针做成可调用的 disconnect |
| SDO 对象 / 指针 | 0x6060 在 activate 前排队；0x6061 用周期内 `ecrt_sdo_request` | 见 B.2 | 释放随 session 结束；未见单独复位 API |
| UI 阻塞与并发 | `waitForPhase(8000)` 在按钮槽里同步等待 | 12:36 成功约 1.8 s；12:38 失败会卡住约 5–8 s | **已确认：连接过程冻结主界面**。重复点击在等待结束前可能再次进入（等待中 `m_connected` 仍为 false）——**同进程连点的竞态是合理假设，本日志未捕获** |

### A.3 「只有第一次能调用成功」——分层结论

不要把三次失败混成一个原因。

1. **主站占用型失败（已确认，但是另一类问题）**  
   12:32:45.794 申请主站失败。这与 2026-11-22 晚上曾有进程卡在 `ecrt_master_sdo_download` 并占用主站的情况同类。处理应是：连接前检测 `/dev/EtherCAT0` / master 是否 busy，给明确提示；进程退出必须保证 release。**不要**建议用户每次 `sudo systemctl restart ethercat` 当常规步骤。

2. **同进程不能再连接（已确认的生命周期缺陷）**  
   没有断开按钮；成功后 `m_connected` 只升不降；`initialize` 非幂等（重复 `new EthercatCycle`，不清理 axes / 信号连接）；`closeEvent` 不释放 IgH。即便硬件总线是干净的，当前程序也做不到「断开 → 再连接」。

3. **跨进程第二次连接卡在 PREOP（已确认现象，根因未闭合）**  
   12:38:38 已重新申请到主站，说明上一次 `ecrt_release_master` 最终生效，不是「主站没放掉」这么简单。但从站 AL 一直是 0x02，WKC 一直是 0，5 s 内没有任何 0x01/0x04/0x08 迁移。第一次成功时约 1.3 s 就到 OP。因此「只是 5 s 太短、从站恢复慢」**不足以单独解释**——更像第二次 activate 后从站没有开始状态机迁移。

   尚未证实、但应从日志/代码上优先排除的假设（按优先级）：

   - 关闭顺序：先记「会话结束」再 `stopJoin` / `ecrt_release_master`，若用户马上再开，偶发碰到总线未静默。本次间隔约 18 s，偏弱，但不能排除 IgH 对 DC / 过程数据映射的内部残留。
   - 第一次会话启用了 DC `assignActivate=0x0300`、Sync0=1 ms（12:36:03.565）。释放后从站若仍处于异常 DC/SAFEOP 相关状态，下一次 mapping 可能停在 PREOP。本会话失败日志**没有**记录 AL Status Code（0x0134）。
   - 第二次日志里 `expected=0`（与第一次刚启动时相同，第一次后来 WKC 恢复）。不能据此断定域没登记，但失败路径缺少「登记了哪些 PDO、activate 返回值、AL Status Code」的诊断。
   - 周期线程 SCHED_FIFO + `mlockall` 在进程退出后由内核回收，不太可能单独造成第二次 PREOP。此项优先级较低。

   **改进方向（不要靠重启 IgH 服务）：** 统一 Session 拥有者，提供 connect / disconnect / reconnect；窗口关闭先 `stopJoin` 并等待 master Idle，再关日志；失败与重连时记录 AL Status Code、WKC expected、域数据大小、activate 前后从站状态；OP 超时改为「可配置超时 + 有限次重试」，重试前执行一次受控的状态回退（例如请求 PREOP/INIT 再重新 activate），而不是无提示地让用户重开程序。

### A.4 本项不建议的做法

- 不要把「每次失败就重启 ethercat 服务 / 重插网线 / sudo」写成标准流程。
- 不要在未理解第二次 PREOP 之前，用自动重连去反复 `request_master` + activate。
- 本轮未改代码，上述均为计划项。

---

## B. 使能与停机（含当前 allowMotion=false 下的可验证性）

### B.1 实际路径

当前界面**没有独立的「使能」按钮**。使能是运动命令的副作用：

```text
PREP「移动」/ MANUAL 同步移动 / 回零 / 自动序列
    → ExperimentRunner::moveMotor / syncMoveToPosition / goHome
    → EthercatAxis::moveToPosition          EthercatAxis.cpp:45-63
         submit(CMD_ENABLE)
         submit(CMD_ABSOLUTE 或 CMD_DELTA)
    → EthercatCycle 命令队列（epoch + seq）
    → cycle_apply_cmds                      cycle_core.cpp:31-98
    → Cia402 FSM 改 controlword，下一周期写入 PDO 0x6040
    → 回报应走 statusword（0x6041）
```

停机 / 界面「急停」：

```text
emergencyButton / prepEmergencyBtn / manualStopAllBtn
    → ExperimentRunner::emergencyStopOnly   ExperimentRunner.cpp:651-656
         EtherCAT 分支：各轴 emergencyStop()，停 dwell 定时器，return
    → EthercatAxis::emergencyStop           EthercatAxis.cpp:71-76
         submit(CMD_DISABLE)
         立即 emit emergencyStopped()   ← 不等待 PDO / statusword
```

`emergencyStop()`（会被 Auto 停止、以及 Manual/Auto 下关闭窗口调用）在 EtherCAT 分支额外 `setState(Ready)`，同样**不**等待反馈，也**不**走 Modbus 那条「2 秒后确认并回零」的路径（`ExperimentRunner.cpp:671-678` vs `689-714`）。

### B.2 门控：哪些命令会被挡住

`cycle_apply_cmds`（`cycle_core.cpp:69-83`）：

- 所有命令先要求 `axis.enabled && axis.present`。这里的 `enabled` 是「配置启用该轴」（`igh_session.cpp:449`），不是 CiA402 Operation Enabled。
- **`CMD_ENABLE`** 额外要求 `mode_confirmed && dc_ready && allow_motion`（第 71 行）。
- **`CMD_DISABLE` 不受 `allow_motion` / `mode_confirmed` / `dc_ready` 限制**（第 80-83 行）。这与「allowMotion=false 应挡住使能、但不应挡住停机」的要求在周期层是对齐的。
- `allow_motion` 运行时还与 `realtime_ok`（FIFO 设置结果）和「配置里是否有 DC 段」相与（`igh_session.cpp:453-454`）。`dc_ready` 目前只表示配置写了 DC，**不是**已锁定分布式时钟。
- 当前推荐硬件配置 `config/config.ethercat.hardware-enabled.json`：`allowMotion=false`（软件门，不是机械已验证参数）。

命令被拒绝时，日志文案被写死为「拒绝(未确认模式/无DC/无实时/allowMotion=0)」（`igh_session.cpp:664-665`），且 `RT_CMD_ACK` **没有写入 `ev.d`**，日志里的 `axis_mask=0` 是记录缺陷，不能当成命令掩码真的是 0。

### B.3 当前工作状态下，使能和急停能否验证？

**使能：当前不能验证已下到伺服，更不能用界面灯判断成功。** 证据：

1. 12:36:03.957 明确记录「allowMotion=false，连接后不会自动使能，命令使能也会被拒绝」。
2. 12:36:05 起至 12:38:05，轴 0 的 0x6061 周期 SDO 回读**持续失败**，`rc=3`（`EC_REQUEST_ERROR`），`abort=0x00000000`，约每秒一条，贯穿整个约 2 分钟会话（`mode_confirmed` 从未变为 true）。
3. 12:37:34.397–12:38:02.097，共 12 条被拒绝命令（seq 5,7,9,…,30），ACK=4。时间分布呈成对出现，与 `moveToPosition` 连续提交 ENABLE+ABSOLUTE 相符。同期 Mode 一直是「准备」，符合用户在 PREP 页点移动。
4. 即便以后把 `allowMotion` 改为 true，只要 6061 回读仍失败，第 71 行仍会拒绝 ENABLE。这是使能路径上的第二道硬门，目前**未在硬件上确认 CSP 运行模式**（0x6060 只在 activate 前排队写入，没有成功回读）。
5. 界面「使能」灯来自 `EthercatAxis::applySnap`：`st.enabled = axis_on && mode_ok`（`EthercatAxis.cpp:104`）。`mode_ok` 依赖 6061，因此灯会一直灭；它也**不是** statusword 的 Operation Enabled 位。`running` / `targetReached` / `fault` / 限位位从未从 0x6041 填充。
6. 没有独立、带显式用户意图的使能入口；连接成功不会自动使能（这点符合设计，应保留）。

**停机：周期层不会被 allowMotion 挡住，但当前也无法验证「硬件已停」。**

- 软件路径会入队 `CMD_DISABLE`，成功时不打拒绝日志（只记录非 APPLIED）。12:35 会话**没有**出现可识别的 DISABLE 成功记录，不能证明用户按过急停，也不能证明 controlword 已写出。
- EtherCAT 分支**没有** Modbus 那种「读状态、确认 !running、再 clearEmergency」的反馈闭环（该闭环还被错误地接到步进 PA 位上，见 C）。
- `emergencyStop()` 在发出命令的同时就 `emit emergencyStopped()`，属于「命令已提交 ≠ 硬件已执行 / 已停」。
- 界面按钮仍叫「急停」。按用户定稿：设备无 STO，安全部分只留空钩子（`igh_session.cpp:673-675` 每周期调用空实现）。软件 `CMD_DISABLE` **不得**被写成物理安全急停。建议文案改为「取消使能 / 软件停止」，并在文档和必要时的旁注中写清边界：只切 CiA402 到 Disable，不切断功率，无限位/超力/STO。
- 停止后能否再次使能：周期层在 DISABLE 后会清 `operation_requested` 并把 FSM goal 设为 DISABLE，理论上允许再次 ENABLE。但当前两条硬门（allowMotion、mode_confirmed）仍然存在；且缺少「statusword 已落到 Switch On Disabled / Ready to Switch On」的确认。**未做硬件往返验证（本轮按要求不测）。**

### B.4 自动使能、回零、队列与「立即停止」

- 连接不会自动使能。这应保持。
- `goHome()`（`ExperimentRunner.cpp:666-668`）= `syncMoveToPosition(0)`，即再走一遍 ENABLE+绝对 0，**不是** CiA402 回零模式，也不是「设软件零点」。PREP「设零」才是 `EthercatAxis::setZero`（记录当前编码器值作偏移，`EthercatAxis.cpp:80-87`）。
- 关闭窗口在 Manual/Auto 时调用 `emergencyStop()`，EtherCAT 路径**不会**隐式回零（Modbus 路径的 `onEmergencyStopConfirmed` 会回零，第 712 行）。验收时应保证 EtherCAT 继续「关窗不隐式回零」。
- 命令队列很浅；DISABLE 与 ENABLE 走同一队列。未发现「状态锁把停机永远卡住」的代码，但 UI 在 `waitForPhase` 期间无响应，急停按钮在连接过程中可能点了也不进周期。连接成功后，停机不应再被 allowMotion 挡住。
- FIFO 失败时设计意图是「诊断交换可继续，motion_ready 为假」。12:35 会话有「SCHED_FIFO 已设置」，此项不是本次拒绝使能的原因。

---

## C. 主页状态机：能否跑通，有哪些明显问题

### C.1 状态、事件与转换

代码中的 `ExperimentState`：Idle、Init、Prep、Ready、ManualTest、AutoTest、Error。

实际会 `setState` 的只有 **Idle（默认）、Prep、ManualTest、AutoTest、Ready**。`Init` 与 `Error` 仅出现在 `onStateChanged` 的显示分支（`mainwindow.cpp:386,391`），**没有任何 `setState(Init/Error)`**，属于死状态。

EtherCAT 连接成功后进入的是 **Prep**（`ExperimentRunner.cpp:204`），不是 Ready。但 `onConnectDevice` 的调试语句写着 “entering ready mode”（`mainwindow.cpp:837`），容易误导。12:36:05.309 日志为 `Mode changed to: "准备"`，与代码一致。

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Prep: initialize 成功（EtherCAT/Modbus）
    Prep --> ManualTest: 切换到手动页且 m_zeroSet==true
    Prep --> AutoTest: 切换到自动页且 m_zeroSet==true
    ManualTest --> ManualTest: 切到手动页（重复进入）
    AutoTest --> Ready: 自动实验全部轮次结束
    AutoTest --> Ready: stopAutoAndReturn / emergencyStop
    ManualTest --> Ready: emergencyStop（非 Idle）
    Ready --> AutoTest: 自动页再点开始且已设零
    Ready --> Prep: 仅当当前已是 Ready，再切回准备页并确认
    Prep --> Prep: 连接已成功后再点连接（被 UI 拒绝，状态不变）
```

到不了的路径（明显问题）：

- **Idle → Init / 任意 → Error**：从未使用。掉线、OP 失败、SDO 失败都不会把主页状态切到 Error；失败只走 inline 错误或 qDebug。
- **EtherCAT 下 Prep → ManualTest / AutoTest**：`enterManualTest` / `enterAutoTest` 要求 `m_zeroSet`（`ExperimentRunner.cpp:401-410`）。`m_zeroSet` 只在连接了 `MotorCoordinator::zeroSetComplete` 的槽里置位（`ExperimentRunner.cpp:314-317`），而该 `connect` 在 **Modbus 初始化分支**，EtherCAT 分支在第 205 行就 return 了。因此 PREP 点「电机设零」时，轴对象会 `emit zeroSetComplete`，协调器也会计票，但 **Runner 的 `m_zeroSet` 不会变，手动/自动页保持禁用**（`applyModeGuard`，`mainwindow.cpp:401-410`）。这是已确认的接线遗漏。12:35 会话从未出现 Manual/Auto 的 Mode 变化，与此相符（即使用户点了设零，标签页也打不开）。
- **任意非 Ready 状态切回准备页**：`returnToPrep()` 第 415 行要求 `m_state == Ready`。从 ManualTest 点准备页时，若尚未被急停打到 Ready，状态会留在 ManualTest，但界面已经在 PREP 页，出现「页签与状态机不一致」。
- 单轴：协调器按 `m_motors.size()` 等待全部到位，只挂了一台伺服时 `size==1`，计数本身可通过。真正卡住的是下面 C.3 的到位判据，不是「必须两台电机」。

### C.2 按钮 / 页签可用性（当前实现）

| 控件 | 启用条件（代码） | EtherCAT 当前实际 |
|---|---|---|
| 加载配置 | 始终可点 | 连接后仍可换文件，但不作用于已运行 session |
| 连接设备 | 始终可点；已连接则提示并返回 | 无断开，无法重连 |
| PREP 移动 M1/M2 | 无状态禁用（只看指针范围） | 会发 ENABLE+移动，当前必被拒绝 |
| PREP / 全局「急停」 | 始终可点 | 发送 CMD_DISABLE，无反馈 |
| 设电机零点 | 始终可点 | 只写软件偏移；**不能解锁** Manual/Auto |
| 手动 / 自动页签 | `hasEverSetZero \|\| isZeroSet` | EtherCAT 下两者保持 false，页签锁死 |
| 同步移动 / 采集 / 自动开始 | 页签锁死后不可达 | 即使打开，移动同样受 allowMotion/6061 限制 |
| 回零按钮 | 始终可点 | 等价于移动到 0，会请求使能，当前会被拒绝 |
| 关闭窗口 | Manual 且位置未到 0±0.05 则拒绝关闭 | 见 C.4；Prep 态可关，但不先释放主站 |

### C.3 步进 PA 位 → 伺服 CiA402 的迁移缺口

旧 `MotorStatus`（`hal/ModbusTypes.h`）按步进 PA 状态字译：到位、回零完成、运行中、故障、使能、正/负软限位。界面 7 盏灯仍按此排列（`mainwindow.cpp:474-480`）。

EtherCAT 轴只填充了 `enabled`（还用错了语义），从不填充 `running`。而 `MotorCoordinator::onMotorStatusChanged` 必须看到 `status.running` 才会置 `m_moveConfirmed`（`MotorCoordinator.cpp:111-119`）；`bothTargetReached` 还要求各轴 `emit targetReached`（`EthercatAxis` **从未发射该信号**）。

后果（代码已确认，硬件自动实验未跑到，故标「逻辑上不可达」而非「已现场复现」）：

- 自动实验即使用户将来打开 Auto 页并允许运动，`onMotorTargetReached` 也不会被触发，序列会停在 MovingToTarget。
- 单轴不会因为「少了一台电机」单独卡死，但会因为没有 running / targetReached 而卡死。
- 界面灯无法表达 CiA402：Switch on disabled / Ready to switch on / Switched on / Operation enabled / Fault。故障灯不会跟着 0x6041 bit3 走。

这些应在后续按「最小改动映射到现有 7 灯 + 内部使用 statusword」处理，**不要重做实验流程或改界面排布**。建议内部改语义，灯的文案以后再和用户确认（「回零完成」对 CSP 软件零点并不适用）。

### C.4 计数 / 毫米 / 零点 / 关窗陷阱

- 当前硬件配置 `unit=counts`，`countsPerUnit` 为空，界面后缀已改为 counts（`applyEthercatUnits`）。这是正确的，不应编造毫米传动比。
- `setZero` 只是软件偏移，不是驱动器回零。`goHome` / 「返回零点」是运动到显示值 0。
- `motorsAtZeroPosition(0.05)`（`ExperimentRunner.cpp:510-519`，关窗用 0.05，切页用默认参数）在 counts 模式下表示「0.05 个计数」。若用户进了 Manual 且未成功设零，编码器绝对值通常远大于 0.05，则：
  - 不能关闭程序（`closeEvent` 第 160-166 行）；
  - 不能切走手动页（第 304-308 行）。
- 若尚未解开页签，用户进不了 Manual，这个陷阱暂时不会被踩到；一旦补上 zeroSet 接线，就会成为严重 UX / 安全性问题（不是机械安全，是「程序关不掉」）。
- 输入框限位在未设零时取 `debugInputLimitMm()`，counts 模式下轴构造为 100000（`EthercatAxis.cpp:10`），只是输入范围，不是机械行程。

### C.5 记录、曲线、定时器残留

- 图表 / DataRecorder / 表头 ini 仍按原 StiffnessTest 工作，与 EtherCAT 无关，可保留。
- `m_dwellTimer`、自动子状态机仍在。EtherCAT 急停会 `stop` 该定时器。
- 位移仍走独立 Modbus；若配置未启用位移，不影响连接。不要为了「清屎山」删掉位移链路。

### C.6 本节结论（先检查能否跑通）

主页状态机在 **PREP 连接成功、读位置/IO、点移动被拒绝、点软件急停入队** 这一层可以走通（12:35 会话已部分证明连接和移动拒绝）。**手动 / 自动实验流程在 EtherCAT 下当前跑不通**：设零解锁未接线，到位信号未迁移，Ready 回流不完整。这些是明显问题，但本方案不重做实验流程，只要求把原流程接到 CiA402 / 单轴现实上。

---

## D. 旧代码精简（最小改动，分类列出）

原则：不把 Modbus 一刀切删除。位移传感器仍走 Modbus RTU；旧电机配置和 `AllDevice.json` / `config.json` 可能还要兼容对比实验。收益必须大于回归风险。

### D.1 可立即删除（有调用或内容证据，风险低）

| 对象 | 证据 | 风险 |
|---|---|---|
| `config/config.ethercat.hardware-pending.json` | IO 别名仍为过期草稿（曾为 2），不是当前推荐配置 | 低。先确认没有外部文档再指向它 |
| 日志文案里把任意 `ACK_REJECTED` 写成同一句话；`axis_mask` 未记录 | `igh_session.cpp:657-670`；12:37 日志全部 `axis_mask=0` | 低。这是修正而不是删功能 |
| `qDebug` “entering ready mode” | 状态实际是 Prep | 低 |

「可立即删除」里**不要**放 Modbus 电机、适配器、PA 位定义：仍被非 EtherCAT 配置和位移路径使用。

### D.2 需先替换后删除

| 对象 | 为什么不能先删 | 替换后再删什么 |
|---|---|---|
| 同进程无 disconnect 的 `m_connected` 一次性标志 | 删标志而不补断开，用户更无法管理会话 | 用 Session 状态机替换后再去掉「只能连一次」的旁路 |
| EtherCAT 与 Modbus 两套 initialize 尾部重复的信号连接 | EtherCAT 漏接 `zeroSetComplete`、急停确认、离线映射 | 抽一层 `wireRunnerSignals()` 共用后再删重复块 |
| `MotorStatus` PA 位在界面灯上的含义 | 直接删灯违反「不改界面排布」 | 先按 statusword 填充相近语义，再考虑改标签文字（需用户确认） |
| `MotorCoordinator` 对 `running` + `targetReached` 的双轴确认 | 自动实验依赖它 | 先让 `EthercatAxis` 按 0x6041 / 目标窗口发出等价信号，再考虑把协调器改为「已启用轴集合」 |
| Modbus 急停确认后的隐式回零（`onEmergencyStopConfirmed` 第 712 行） | 只影响 Modbus 路径 | EtherCAT 已绕开；若统一急停语义，应先改接口再删隐式回零 |
| 根目录 `config.ethercat.json`、过期设计稿、`logs/alias-compat-before/` 备份树 | 可能被对照，不确定是否还有人打开 | 在文档中标明「非运行配置」后，下一轮再归档 |
| `IMotor::initialize/requestStatus/requestSpeed` 在 EtherCAT 轴上的空实现 | 接口还被 Modbus 使用 | 等接口分层后再收 |
| 安全空钩子每周期调用 | 用户要求留接口 | 保留符号，不要删 |

### D.3 保留：兼容或公共逻辑

- `hal/ModbusRtuAdapter`、`ModbusDisplacementSensor`、位移轮询线程：位移仍可能启用。
- `ModbusMotor` / `ModbusLoadCell` / `AllDevice.json` / `config.json`：旧步进+模拟量方案的兼容入口，在用户明确丢弃前保留。
- `mainwindow.ui` 布局、图表、表头、实验记录、PREP/MANUAL/AUTO 三页结构：用户要求保持 StiffnessTest 原样。
- `trajectory`（无 / 梯形 / S 形）、`force_calib` 三次校准、别名寻址、设备独立启禁、CSP 自定义控制律钩子、空安全钩子：这是新方案的正式功能，不是屎山。
- `tests/test_core.cpp`、`tests/hw_nonmotion.cpp`：分别用于离线核心测试和非运动探针，保留。
- `docs/HOST_TEST.md`：已有测试说明，本方案不覆盖。

### D.4 不要做的「大重构」

不要现在拆成全新应用框架、不要替换 Qt 状态机库、不要引入共享内存/新进程模型、不要为了清代码先砍掉双后端。生命周期和反馈闭环的最小新增是：**一个 IgH Session 拥有者**（connect/disconnect/reconnect、release 顺序）、**命令 ACK 与 statusword 反馈**、**共用的 Runner 信号接线**。能用现有类修补就不要新加一层框架。

---

## E. 建议落地批次与验收矩阵

下列每条均标明「本轮已执行 / 仅计划」。本轮全部为**仅计划**（分析与文档），不实施。

### E.1 P0（先让连接可重复、使能/停止可观察）

1. **统一 IgH Session 拥有者**（计划）  
   改动焦点：`ExperimentRunner.cpp`、`EthercatCycle.cpp/.h`、`mainwindow.cpp`、`main.cpp`。  
   提供 `connectBus` / `disconnectBus` / `reconnectBus`；`initialize` 幂等；失败与退出都 `stopJoin` + `ecrt_release_master`；先释放主站并确认 Idle（或超时记录），再 `session_log_close`。窗口关闭走同一路径。重复点击与连接中的按钮要做忙等/禁用，避免并发 initialize。

2. **重连诊断与第二次 PREOP 失败**（计划）  
   改动：`igh_session.cpp`。记录 AL Status Code、域 expected WKC、activate 结果；OP 超时可配置；失败后受控回退再有限重试。禁止把重启 IgH 服务当默认修复。

3. **0x6061 确认策略**（计划）  
   先查清 `EC_REQUEST_ERROR`（邮箱、请求复用、超时、对象访问）。在确认前，不要用「一直失败的 6061」静默挡住以后的使能。可选：activate 前的 0x6060 写入以可检查的方式确认，或在运行中用预操作/非周期 SDO 做一次回读。未确认不能假装 CSP 已验证。

4. **显式使能 / 取消使能 + 反馈**（计划）  
   不改页面排布的前提下，给现有控件或最小必要入口绑定「显式用户意图」的使能/取消使能（若必须用现有按钮，至少把「移动即暗含使能」变成可配置，并在日志中分开记录）。`CMD_ENABLE` 继续受 `allowMotion`、实时、DC 配置约束；`CMD_DISABLE` 继续不受 `allowMotion` 限制。ACK 日志必须记录 type、axis_mask、真实拒绝原因。界面灯或日志用 statusword 确认：使能 → Operation Enabled；取消使能 → 已离开 Operation Enabled。命令已接受 ≠ 硬件已执行。

5. **接线遗漏与关窗陷阱**（计划）  
   EtherCAT 分支补上 `zeroSetComplete` → `m_zeroSet`。`motorsAtZeroPosition` 在 counts 模式使用计数容差，避免 0.05 mm 语义误用导致关不掉窗。关窗不隐式回零（EtherCAT 保持现状并加测试）。

6. **日志目录**（计划）  
   启动时若配置已指定 `logDir`，应能切换或至少把绝对路径写入页眉；或强制通过 `scripts/run-stiffness.sh` 启动并在文档中写死。这是体验问题，但会直接影响以后排障。

### E.2 P1（让原实验状态机在单轴伺服上跑通）

- 把 0x6041 映射到 `MotorStatus` 的现有 7 灯（语义对照表先内部使用，文案变更需用户点头）。
- `EthercatAxis` 发出与协调器兼容的 `running` / `targetReached`（按目标窗口，而不是步进到位位）。
- 理顺 Prep / Manual / Auto / Ready 回流：从 Manual 回 Prep 不应要求先到 Ready；Init/Error 要么真正使用（掉线、OP 失败），要么从 UI 文案中退出，避免死状态。
- 「急停」文案改为「取消使能 / 软件停止」，并写清非 STO。
- `goHome` 与「设零」的语义在界面或文档中分开。
- 单轴时协调器只等待已启用轴。位移未启用不应挡测试。

### E.3 P2（精简与配置整理）

- 归档 `hardware-pending` 和过期根配置，文档标明唯一推荐路径。
- 抽共用 `wireRunnerSignals()`，去掉双后端重复 connect。
- 评估 Modbus 电机路径是否仍要编进默认构建（默认保留）。
- 清理误导日志、重复 logLine、无调用的空请求函数（在接口允许时）。

### E.4 验收矩阵

| 编号 | 场景 | 期望 | 环境 | 本轮 |
|---|---|---|---|---|
| O1 | 离线 fake backend：N 轮 connect / disconnect / reconnect | 每轮成功，无泄漏，主站模拟对象释放，epoch 递增，重复点击幂等 | 离线测试 / 临时 harness，不申请真实 master | 计划 |
| O2 | 离线注入：request 失败、activate 失败、OP 超时、部分从站缺席 | 有明确错误，能回到可再次连接的干净状态，不出现「设备已连接」死锁 | 离线 | 计划 |
| O3 | 关闭窗口 | 不隐式回零；先释放再记会话结束；Manual 未到零时的拦截在 counts 下合理 | 离线 + 之后硬件非运动 | 计划 |
| O4 | 线程与资源 | stopJoin 可汇合；重复 start 不泄漏；进程退出后无残留 FIFO 线程 | 离线 / 本机观察 | 计划 |
| H1 | 硬件非运动：连接进入 OP，连续读 WKC / IO / 实际位置 / CSP 与 DC 诊断 | 首次与第 2、第 3 次启动均能进 OP；日志含 AL Status Code；6061 或替代确认有结论 | 真实总线，**不使能、不运动** | 计划（12:35 仅第一次成功，第二次失败，**不能算已验收**） |
| H2 | 显式使能后读 statusword，再显式取消使能并再读 | 软件命令与 0x6041 一致；allowMotion=false 时使能被拒、取消使能仍可下发 | 真实总线，悬空允许，但需用户到场确认；本轮不做 | 计划 |
| H3 | 运动（梯形 / S 形 / 无规划）、回零、自动实验 | 留待用户后续测试 | 真实总线 | **不做**（用户硬件悬空也不是本轮授权） |
| H4 | 进程退出后 | `ethercat master` 为 Idle，从站回到 PREOP，无残留占用 | 本机只读 | 调查结束时现场是 Idle/PREOP，但这只说明当时无进程，**不是**对关闭路径的专项验收 |

禁止把「代码已写」或「test_core 通过」勾成 H1/H2。

### E.5 建议的接口形态（最小，供下一轮实现时对齐）

```text
class EthercatSession（或扩 EthercatCycle，不必强行新增文件）:
    start(cfg) / stop() / join()
    phase() / lastError()
    requestEnable(mask, epoch) / requestDisable(mask, epoch)
    snapshot() 含 statusword、al_state、wkc、mode_confirmed、dc_config_present

ExperimentRunner:
    connectDevices() / disconnectDevices()   // 可重复
    已有 emergencyStopOnly() 明确为软件取消使能
```

不强制新加很多类。优先把拥有权和反馈补进现有 `EthercatCycle` + `ExperimentRunner`。

---

## 附录：调查时的现场只读状态（2026-11-23 12:53:51 CST）

- 无 StiffnessTest 进程。
- `/dev/EtherCAT0` 存在，属主 `root:ethercat`，mtime 11:35 CST 附近（与当日重启后设备节点一致）。
- `ethercat master`：Phase Idle，Active no，从站数 2。
- 伺服：Alias 1，PREOP，Vendor 0x766，Product 0x402，Rev 0x204，DC 64-bit。
- 本轮未对从站做 SDO/PDO 写、未 rescan/restart、未使能、未运动、未杀进程。

---

## 需要用户现在就知道的问题（不是吓你，是避免误判）

1. **现在不要认为「再点一次连接」一定能进 OP。** 你已经在 12:38:43 CST 遇到第二次连接 5 秒卡在 PREOP 的失败。根因还未修。若再试，请先看主站是否 Idle；若再次失败，把新日志留下即可，不必先重启 IgH 服务。
2. **当前配置下电机不会被这套软件使能起来**（`allowMotion=false`，且 6061 回读一直失败）。12:37 之后的移动操作都只是被拒绝的命令，不是伺服已经在跑。这与「悬空所以可以动」无关——程序自己把使能挡住了。
3. **界面上的「急停」只是软件取消使能，不是 STO，也还没有 statusword 确认。** 不能当物理安全措施用。
4. **手动/自动实验页在 EtherCAT 下目前打不开**（设零信号没接到 `m_zeroSet`）。不是你操作漏了，是接线漏了。
5. **若直接运行 `build-igh/StiffnessTest` 而不是 `scripts/run-stiffness.sh`，日志在 `build-igh/logs/sessions/`。** 查问题时先看这里。

本方案只交付分析与计划，不包含代码修改。
