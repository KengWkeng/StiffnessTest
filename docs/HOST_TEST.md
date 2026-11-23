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
- 位移总线（当前推荐硬件配置里位移仍是禁用）。
- 实时最坏延迟或 WKC 长期统计（OP 后仍有少量 WKC 不完整）。

更完整的实施说明见 `docs/ethercat-improvement-plan.md` 文首。
