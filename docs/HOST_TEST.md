# 本机编译、连接与测试说明（liumj-Ubuntu）

时间：2026-11-23，Asia/Shanghai（UTC+8）
目录：`/home/liumj/projects/StiffnessTest-ethercat-first`

源码是本机工作树，不是 GitHub PR #3。未 push、未合入。

## 唯一推荐启动方式

程序不自动加载配置，不自动连接，不自动使能。

```bash
/home/liumj/projects/StiffnessTest-ethercat-first/scripts/run-stiffness.sh
```

等价于：

```bash
cd /home/liumj/projects/StiffnessTest-ethercat-first
export LD_LIBRARY_PATH=/home/liumj/Qt/6.12.0/gcc_64/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
export STIFFNESS_LOG_DIR=/home/liumj/projects/StiffnessTest-ethercat-first/logs/sessions
./build-igh/StiffnessTest
```

然后在界面点「加载配置」，再点连接。

| 用途 | 配置文件 |
|---|---|
| **真实单轴+IO，允许你手动使能**（推荐做使能/运动测试时用） | `/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-enabled.json` |
| 只连接和读数，拒绝使能 | `/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.hardware-readonly.json` |
| 离线界面冒烟（全部禁用，不申请主站） | `/home/liumj/projects/StiffnessTest-ethercat-first/config/config.ethercat.offline.json` |

不要使用 `docs/history/` 下的旧 JSON。

日志目录默认由配置中的相对路径 `logs/sessions` 或环境变量 `STIFFNESS_LOG_DIR` 决定。推荐启动脚本会把日志写到 `/home/liumj/projects/StiffnessTest-ethercat-first/logs/sessions/`。
会话文件名形如 `stiffness-YYYYMMDD-HHMMSSmmm.log`，时间戳为 CST（UTC+8），每行带 `mono_ns`。也可用环境变量 `STIFFNESS_LOG_DIR` 改目录。不往界面增加调试信息。

**测试前请先关闭已经打开的 `StiffnessTest`。** 同时只能有一个进程申请 `/dev/EtherCAT0`。

## 界面按钮含义

- 「连接设备」按钮始终可点，不会因为忙碌而变灰：未连接时是「连接设备」，连接中再点是「取消连接」，已连接时是「断开连接」，断开中显示「正在断开」，重复点击不重入、不新建会话。断开不是急停。取消会贯穿申请主站、配置、激活、等待 OP 和重试；清理完成前不能再开新会话。
- 只有「加载配置」在连接、运行或清理期间变灰，主站彻底释放、回到空闲后恢复。
- 准备页和手动页的分组标题都是「硬件调试」。按钮排成上下两行、每行三个：第一行使能全部电机 / 取消使能全部电机 / 解除快停；第二行设置零点 / 力传感器置零 / 位移传感器清零。使能/取消使能操作 CiA402 状态机。取消使能使用 Shutdown（控制字 `0x0006`），不是 Disable Voltage。没有单独的清理按钮。
- 「急停」保持独立：CiA402 快停（PDO 每周期锁存 `0x0002`，并并行发邮箱 SDO）。**不是 STO**，也不能保证硬实时刹停。解除快停后不会自动再使能。
- 状态灯只显示状态，不显示位置等数值。来源是 PDO 状态字 `0x6041`（正确 CiA402 掩码；驱动快停只在状态为 Quick Stop Active 时点亮）。灯项：到位、驱动快停、运行中、故障、使能、已接通、软件快停锁存。反馈无效时显示未知，不把过期绿灯留下。

当前轴单位是编码器计数，配置里没有机械速比，界面数值不要当成毫米。限位/超力只留空接口。现场驱动器没有 STO。本轮不会改写 `0x605A` / `0x6085`。

## 建议测试步骤（使能和运动请你自己做）

1. 结束旧界面进程（若仍在运行）。
2. 运行上面的 `run-stiffness.sh`。
3. 先加载 `config.ethercat.hardware-readonly.json`，点连接：应能看到编码器位置和 IO 0/1 读数；「使能」应被拒绝。
4. 断开后可再连一次，确认不必重启 IgH。进入 OP 可能需要数秒。
5. 若要试使能或运动，改为加载 `config.ethercat.hardware-enabled.json`。在准备页点「使能全部电机」，再点运动；急停后需「解除快停」再使能。不要期望关窗口会自动回零。
6. 查日志目录中的对应会话文件。

## 本轮已验证与未验证

已验证（2026-11-23，Asia/Shanghai / CST）：

- `build-sim`、`build-igh` 编译通过；`stiffness_core_tests`、`stiffness_session_tests`（模拟域，不占真实主站）通过。
- 用户于 2026-11-23 试用后反馈「现在这一版本基本可用」。这是试用反馈，不表示使能、运动和快停已全部手测通过。
- 离线 offscreen GUI（`stiffness_gui_tests`，同一 `MainWindow` 事件循环，未链接 IgH）：`connectButton` 在空闲/连接中/已连接/断开中均 `isEnabled()`；点击会实际触发连接、取消、断开；断开中连点幂等；只有 `loadConfigButton` 在连接/运行/清理时禁用，Idle 后恢复；准备页与手动页「硬件调试」分组为 2×3 网格；窄窗/宽窗及 100%/125%/150% 字号下按钮文字不被裁剪；状态灯按 `0x6041` 变绿，反馈无效后不再保持绿灯；未启用轴标题为「未启用」。布局截图见 `logs/gui-layout-*.png`。
- 真实 GUI 路径（`stiffness_gui_igh_tests`，offscreen 同一 `MainWindow`，配置 `config.ethercat.hardware-readonly.json`，**未使能、未运动**），2026-11-23 14:13:15–14:13:21 CST：
  - 点击「连接设备」进入 OP；按钮保持可点，文案为「断开连接」；「加载配置」禁用。截图：`logs/gui-igh-connected.png`。
  - 点击「断开连接」后进入「正在断开」，连点保持幂等，不新建会话；清理完成后按钮回到「连接设备」，「加载配置」恢复，主站 `Phase: Idle / Active: no`。
  - 再次连接后立刻取消，主站释放并回到 Idle。
  - 同一窗口再连接进入 OP，再断开，主站再次 Idle，从站回到 PREOP。
- 此前独立进程非运动探测（只读配置）也可进入 OP，读编码器和 IO，`0x6061=8`。那不能代替上面的 GUI 路径。

未验证：

- 你在可见窗口里手测使能、运动、快停斜坡和状态灯（本轮自动化只用了只读配置，不会使能）。
- 伺服偶发停在 PREOP、IO 已进 OP 的根因（已用取消安全的重试缓解，不是只加超时）。
- ThreadSanitizer（本轮未跑）。
- 位移总线此前在推荐硬件配置里是禁用的；2026-11-23 20:50 CST 已在 `config.ethercat.hardware-enabled.json` 与 `config.ethercat.hardware-readonly.json` 启用同一条 RS485 总线（`/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B0049UNK-if00-port0`，对应 `/dev/ttyUSB0`，38400 8N1，站号 1/2）。只读 FC03 查询已通过，GUI 连接后的连续轮询仍待你加载新配置后确认。详见 `docs/serial-displacement-check.md`。
- 实时最坏延迟或 WKC 长期统计（OP 后仍有少量 WKC 不完整）。

更完整的实施说明见 `docs/ethercat-improvement-plan.md` 文首。


## 2026-11-27 更新：双轴单轨迹、归零持久化与配置化导程

时间：2026-11-27，Asia/Shanghai（UTC+8）

### 双轴同步机制

实时周期里只有一个虚拟主轴轨迹规划器。同步运动（手动同步移动、自动实验多步、回零）向 RT 线程提交**一条** `CMD_ABSOLUTE`，掩码覆盖全部已启用轴。规划器输出公共相对位置 \(s(t)\)，同一 EtherCAT 周期内映射：

`target_i = zeroCounts_i + s(t) * direction_i`

`direction` 仍从配置读取，只能是 `1` 或 `-1`。只启用 1 轴时映射 1 轴；启用 2 轴时同周期原子映射。

单轴微调（准备页/手动页对某一轴点动）只改该轴目标，不带动另一轴。下一趟同步运动仍从虚拟主轴的理想指令 \(s_{cmd}\) 衔接，不会把伺服稳态跟随误差累加进下一段。明显的双轴机械偏差请手动或机械调整；不做斜坡追齐或交叉耦合。

点击「设置零点」时，RT 线程在同一周期锁存所有已启用轴的 `zero[i] = actual[i]`，并把虚拟主轴逻辑位置复位为 0。允许反复微调与重复归零。锁存成功后会把各轴 `zeroCounts` 原子写回**当前加载的配置文件**。下次启动加载该配置后自动恢复零点。若轴尚未归零，`zeroCounts` 可为 `null`。

同步运动前会做全有或全无检查：任一已启用轴未使能、有故障或处于快停锁存，整条命令拒绝。运行中若有一轴故障或意外掉出使能，同周期对全部已启用轴快停，避免别劲。

### 新增 / 明确的轴配置字段

写在每个 `axes[i]` 下：

| 字段 | 含义 | 默认 |
|---|---|---|
| `inputScaleOp` | `"multiply"` 或 `"divide"`，作用于输入框数值 | `"multiply"` |
| `inputScaleFactor` | 正数倍率。下发：`multiply` 时 `s = user * factor`，`divide` 时 `s = user / factor`，再乘 `direction`、加 `zeroCounts`，四舍五入为 int32 | `1.0`（若同时存在旧字段 `countsPerUnit` 且未写 `inputScaleFactor`，则沿用 `countsPerUnit` 作为 multiply 倍率） |
| `softLimitForward` / `softLimitReverse` | 软件输入位置限幅，单位与 `unit` 相同，驱动界面输入框范围 | 未写时：`counts` 为 `100000` / `-100000`，其它单位为 `60` / `-60` |
| `unit` | 界面输入框后缀与位置显示单位，例如 `"mm"`、`"counts"` | 空则按是否为计数模式推断 |
| `zeroCounts` | 该轴软件零点的编码器计数；`null` 表示尚未持久化 | `null` |
| `direction` | 安装方向，`1` 或 `-1` | `1` |
| `countsPerUnit` | 旧兼容字段，不要与新倍率字段同时当成两套标准 | `null` |

反向显示系统内位置时做严格逆运算。现行三份配置已补上这些字段，并保留原有伺服、IO、别名、DC、位移串口（`/dev/serial/by-id/...`，38400 8N1，站号 1/2）等参数。

### 界面与有效数位

- 每个轴「系统内位置」下方增加灰色小字，实时显示 `原始编码器: <counts> counts`；反馈无效时为 `原始编码器: --`。
- 位移传感器按手册 100 nm/count = 0.0001 mm，界面与 CSV 显示 4 位小数（此前为 3 位）。
- 力传感器校准值仍为 3 位小数，原始计数 0 位（默认系数为恒等变换时 y 等于原始计数，并非已证实的物理牛）。
- 电机位置小数位由 `unit` 与导程倍率决定：`counts` 为 0 位；例如 `multiply` 且 `factor=10000` 时为 4 位。

### 建议测试（使能和运动仍请你自己做）

1. 结束旧界面进程（若仍在运行）。
2. 运行 `scripts/run-stiffness.sh`，加载 `config.ethercat.hardware-enabled.json`（或只读配置做读数）。
3. 连接后确认位移与编码器读数、灰色原始编码器小字。
4. 使能全部电机后可单轴微调，再点「设置零点」，确认配置文件出现/更新 `zeroCounts`，界面位置回到 0。
5. 手动同步移动与自动实验应两轴同时走同一条相对轨迹。急停后需解除快停再使能。

### 准备页急停与手动运动锁定（2026-11-27 续）

- 准备页电机操作区原先的「停机/取消使能」（`prepEmergencyBtn`，在「移动 M1」右侧；电机 2 区域没有对应按钮）已与右上角「急停」完全一致：文案均为「急停」，同一套红色样式与提示，并且都调用 `emergencyStopOnly()`（CiA402 快停，不是普通停止或取消使能）。
- 手动实验页在一次同步移动尚未完成时，会锁定目标输入框（`syncTargetSpinBox`）和「同步移动」按钮，逻辑层也会拒绝第二次目标。回零与急停在锁定期间仍可操作（回零会替换当前目标但保持锁定，直到新运动结束）。
- 锁定会在以下情况可靠解除：到位、急停、取消使能/掉使能、故障、断开连接、离开手动模式、以及命令被拒绝/过期/超时（避免界面永久锁死）。

### 自动实验：急停并回原点 + 四参数配置（2026-11-27）

自动测试页原「取消」按钮已改为 **「急停并回原点」**。点击后的流程：

1. 立即中止正在运行的自动实验；
2. 对全部已启用电机下发 CiA402 快停（PDO 锁存 0x0002 + 邮箱 SDO）；
3. 等待全部已启用电机进入快停/Switch-On-Disabled，且位置连续稳定（超时保护；故障或断开则中止并报错，保持快停）；
4. 若 `allowMotion=false` 或未连接：完成急停后明确提示无法回原点，不会挂死；
5. 确认刹停后，仅在本次流程内：清除快停锁存 → 重新使能并等待 Operation Enabled → 以轴配置的 **maxSpeed**（虚拟主轴轨迹限幅，不是更低的实验速度）同步回到相对位置 0（各轴 `zeroCounts`）；
6. 回原点过程中若再点右上角/准备页「急停」，或出现故障/断开，立即中止回零并保持快停锁存。

自动实验四个参数（位置单位与轴 `unit` 相同，是导程倍率换算后的实际位置）：

| 配置字段（`autoTest`） | 界面名称 | 含义 |
|---|---|---|
| `endPosition` | 终点位置 | 加载/卸载行程终点 |
| `stepInterval` | 分度值 | 每步步长，须大于 0 且不超过终点绝对值 |
| `rounds` | 测试轮数 | 正整数 |
| `dwellTimeMs` | 停留时间 | 到位后停留毫秒 |

界面分成 **参数输入**（可编辑 +「确认」）和 **当前生效参数**（只读）两部分。未点确认不会改变已生效实验参数。确认时校验软限位与步长，通过后原子写回当前加载的 JSON，并刷新生效区。重新加载配置或切换导程/单位时两边同步刷新。

右上角连接状态只显示「未连接 / 连接中 / 已连接 / 正在断开」，不再显示 `COM3` 或串口路径。

- 已加载配置后即可打开「自动测试」页编辑并确认四个实验参数，不必先连接设备；「开始实验」和「急停并回原点」仍仅在总线已连接且进入准备/就绪等可运动状态后可用。

## 直线步进（本机暂存）

第三轴 CL3B-EC503 已在本机 `stiffness-v1-ethercat` 工作树上重写接入，但 **硬件配置默认 `linearAxis.enabled=false`**。当前现场总线没有步进从站，连接三站（伺服1、伺服2、IO）不应要求 alias 3。

将 `enabled` 改为 true 之前，请确认：

1. 驱动器已在总线、别名为 3，铭牌为 CL3B-EC503（不要和 EC507 搞混）；
2. `0x2000` 的 1.2 A（写入 12）按峰值理解；若 1.2 A 是额定电流，先改配置再使能；
3. 导程/`inputScaleFactor`/`unit` 已按实际脉冲当量填写；
4. 「急停并回原点」只会快停此轴，不会给它回零或再使能。

尚未在真实 CL3B 总线上做过连接/使能/JOG/设定位置试验。

- 直线步进默认 FreeRun（`linearAxis.dc=null`），不配置 SYNC0；原因见 README。伺服轴 DC 不要改。
- 等待全体进 OP 的超时为约 15 秒；0x6061 在全部进 OP 之后才读，失败后间隔 200 ms 重试。使能排队的 8 秒从全部进 OP 之后起算。断开或超时时界面与会话日志会写明使能未下发的原因。
