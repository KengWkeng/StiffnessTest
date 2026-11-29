# StiffnessTest EtherCAT 版本

这是刚度测试控制系统的 **EtherCAT 版本**分支说明，不是仓库默认 `master` 上的原 Modbus 电机/力传感器版本。

网页上切换到本分支后，右侧绿色 Code 按钮给出的仍是仓库地址，普通 `git clone` 会落到默认分支 `master`。要直接取得本分支，请用：

```bash
git clone -b stiffness-v1-ethercat https://github.com/KengWkeng/StiffnessTest.git
```

当前现场设备约定：

- 一台乐创 LC10E 伺服，CiA402 CSP（别名 `1`）
- 一块 EC3A-AE0830 模拟量输入，力通道 0/1（别名 `0`，需结合物理位置寻址）
- 位移仍走 Modbus RTU；现行硬件配置已在同一条 USB-RS485 总线上启用站号 `1`、`2` 两台位移计，串口路径、波特率和帧参数从配置读取，不是写死在代码里。

电机与力采集以 EtherCAT 为主路径；旧的 Modbus 电机、Modbus 力传感器代码已从本分支源码中删除。安全限位/超力仍只留空接口，现场驱动器没有 STO。

用户于 2026-11-23 试用后反馈「现在这一版本基本可用」。这是试用反馈，**不表示使能、运动、快停斜坡和实时性能已经全部验证通过**。2026-11-27 起又增加了双轴单轨迹同步、导程/限幅配置化、自动实验「急停并回原点」和四参数写回等能力，详见下方说明和 [`docs/HOST_TEST.md`](docs/HOST_TEST.md)。

## 运行入口（本机已安装 IgH 与 Qt 6.12 时）

程序不自动加载配置，不自动连接，不自动使能。

```bash
/home/liumj/projects/StiffnessTest-ethercat-first/scripts/run-stiffness.sh
```

等价于在工作树中：

```bash
export LD_LIBRARY_PATH=/home/liumj/Qt/6.12.0/gcc_64/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
export STIFFNESS_LOG_DIR=/home/liumj/projects/StiffnessTest-ethercat-first/logs/sessions
./build-igh/StiffnessTest
```

然后点「加载配置」，再使用「连接设备」按钮。

更完整的本机步骤见 [`docs/HOST_TEST.md`](docs/HOST_TEST.md)。

## 构建依赖

- Qt 6（Widgets、SerialBus、Charts；测试需要 Test）
- 真实主站路径需要 **IgH EtherCAT Master**（编译时 `STIFFNESS_IGH=ON` 并提供 `IGH_INCLUDE_DIR`），链接 `libethercat`
- 默认/模拟构建（`STIFFNESS_IGH=OFF`）不申请真实主站，用于离线界面和逻辑测试

```bash
cmake -S . -B build-sim -DCMAKE_PREFIX_PATH=/path/to/Qt/gcc_64 -DSTIFFNESS_IGH=OFF
cmake --build build-sim -j
# 真实主站（示例）
cmake -S . -B build-igh -DCMAKE_PREFIX_PATH=/path/to/Qt/gcc_64 -DSTIFFNESS_IGH=ON -DIGH_INCLUDE_DIR=/usr/include
cmake --build build-igh -j
```

## 配置文件

只使用 `config/` 下的现行文件，不要加载 `docs/history/` 里的旧 JSON。

| 文件 | 用途 |
|---|---|
| `config/config.ethercat.hardware-enabled.json` | 现场硬件（轴、IO、位移总线），允许你手动点使能后做运动测试 |
| `config/config.ethercat.hardware-readonly.json` | 只连接和读数，拒绝使能 |
| `config/config.ethercat.offline.json` | 离线界面冒烟，不申请主站 |

配置里的速度、加速度、加加速度是**软件限幅**，不是已经验证过的机械参数，不能当成安全行程或物理标定。每轴可配置 `unit`、`inputScaleOp`（`multiply` / `divide`）、`inputScaleFactor`、软限幅和 `direction`（`1` 或 `-1`）：输入框数值先按导程倍率换算，再叠加零点并取整下发。未另行配置时单位为编码器 **counts**，不要默认当成毫米。点「设置零点」会把各轴 `zeroCounts` 写回当前加载的配置；仓库里这三份示例配置的 `zeroCounts` 保持为 `null`，由你在本机归零后生成。

自动实验的终点位置、分度值、测试轮数和停留时间在配置的 `autoTest` 段，并与界面「参数输入 / 当前生效参数」对应；只有点「确认」后才会校验、生效并写回当前加载的 JSON。位置参数与上面的导程倍率和软限幅使用同一套实际位置。

日志目录由配置中的 `logDir`（默认为相对路径 `logs/sessions`）或环境变量 `STIFFNESS_LOG_DIR` 决定。会话文件名带 CST 时间戳和 `mono_ns`。诊断写入日志文件，不在界面上增加调试信息。

## 连接、使能与急停

- 「连接设备」按钮始终可点：空闲时连接，连接中再点取消，已连接时断开，断开中显示「正在断开」且连点不重入。取消会贯穿申请主站、配置、激活、等待 OP 和重试。清理完成前不会开新会话。
- 只有「加载配置」在连接、运行或清理时变灰，主站释放并回到空闲后恢复。
- 准备页和手动页的分组标题为「硬件调试」，按钮排成上下两行（每行三个）：使能全部电机 / 取消使能全部电机 / 解除快停；设置零点 / 力传感器置零 / 位移传感器清零。使能与取消使能操作 CiA402 状态机（取消使能使用 Shutdown `0x0006`）。
- 「急停」保持独立，目标是 CiA402 快停（PDO 锁存控制字 `0x0002`，并并行发邮箱 SDO）。**这不是 STO**，也不保证硬实时刹停。解除快停后不会自动再使能。准备页电机旁的「急停」与右上角「急停」文案、样式和逻辑一致。
- 右上角连接状态只显示「未连接 / 连接中 / 已连接 / 正在断开」，不再拼接或显示 `COM3` 或串口路径。各组相邻操作按钮统一最小高度并对齐宽度。
- 手动测试在「同步移动」执行期间锁定目标输入和再次下发，直到到位、急停、掉使能、故障、断开、离开手动页或命令被拒绝/超时后才解锁；「返回零点」和急停仍可点。
- 自动测试页的「急停并回原点」会先中止实验并对已使能电机快停刹停，再解除快停、重新使能，以轴配置允许的最大速度经虚拟主轴回到相对原点。回原点中途若普通急停、故障或断开，会中止并保持快停锁存。加载配置后即可打开自动页编辑参数；「开始实验」和「急停并回原点」仍需已连接且进入可运动状态。

## 直线步进（CL3B-EC503，本机暂存、尚未推送）

第三轴是解耦的手动轴，配置对象为顶层 `linearAxis`，**不要写入 `axes[]`**，也不进入虚拟主轴或自动试验轨迹。

- 身份按 ESI：**CL3B-EC503**，Vendor `0x4321`，Product `0x0A00`，Revision `0x0001`。别名约定为 3（AE0830=0，伺服 1/2）。
- 本轴运行 PP（设定位置）和 PV（按住 JOG），按手册 §6.8.1 使用 **FreeRun**，配置里 `dc` 为 null，不写 SYNC0。ESI 另有 AssignActivate `0x0000`。这样以后把 `enabled` 改为 true 时，不会再叠加约 5 秒 DC 锁定等待。两路 SV660 的 DC `0x0300` 不变。若以后改为 CSP，再为其单独打开 DC。
- 现行 `config.ethercat.hardware-enabled.json` 里已有完整 `linearAxis` 块，但 **`enabled` 必须为 false**。现场总线仍是伺服 1、伺服 2、IO 三站；若此时启用第三轴，连接会因找不到 alias 3 而失败。
- 设定位置走 PP（轮廓由驱动器完成），按住 JOG 走 PV。连接时把 0x1600/0x1A00 一次性改写成合并映射（内容取自 ESI 预置 0x1601/0x1602，去掉重复对象），运行中不重映射。不要给这路轴写 `0x6060=8`。
- `peakCurrentA: 1.2` / `peakCurrent01A: 12` 写入对象 **0x2000**。手册中 0x2000 是**峰值**电流（单位 0.1 A）。这里按用户给出的 1.2 A 当作峰值写入 12。若 1.2 A 实际是额定电流而不是峰值，使能前必须改这个值。
- 「使能全部 / 取消使能全部 / 解除快停 / 系统急停」在 `includeInSystemEnable` / `includeInSystemQuickStop` 为 true 时包含此轴。出厂快停（0x605A=2）后会掉使能，必须先解除快停再使能。
- 自动测试「急停并回原点」只对此轴急停：不回零、不重新使能。
- 界面在状态灯和「准备/手动/自动」选项卡之间有始终可见的「直线步进」操作区（位置 + 灰色「原始脉冲」、目标位置/移动、JOG 反/正、使能/取消使能/设零点）。只做软件设零，不做驱动器 HM。

本改动先只放在本机工作树，不推远程、不改 `master`。

## 已验证与未验证（请以 `docs/HOST_TEST.md` 为准）

已在本机做过：IgH 开/关两种构建；核心与会话（模拟）测试；离线 offscreen GUI 测试；同一 MainWindow 下用只读配置做真实连接 / 取消 / 断开 / 再连接（未使能、未运动）。独立进程只读探测曾进入 OP，能读编码器和 IO，CSP 回读为 8。位移计曾在同一 RS485 总线上按配置查询站号 1、2 并读到有效响应（未做清零或其他写操作）。

手动/自动同步运动改为单一虚拟主轴轨迹：RT 周期内只规划一份相对位移，同周期按各轴 `zeroCounts` 和 `direction` 映射；连续使能时下一段从理想指令位置衔接，不把稳态跟随误差累积进下一段。每轴系统内位置下用灰色小字显示原始编码器 counts。位移界面与 CSV 按手册保留到万分之一毫米（4 位小数）。

**尚未由你在可见窗口里完成确认**：使能、双轴同步运动、快停斜坡、「急停并回原点」实机路径与状态灯手测。伺服偶发停在 PREOP（IO 已进 OP）的根因尚未完全定位。进入 OP 后仍可能出现少量 WKC 不完整，不能当成实时指标已达标。

## 文档

- 现行本机说明：[`docs/HOST_TEST.md`](docs/HOST_TEST.md)
- 重构与实施状态（文首为现行说明，文末 12:47 分析原稿已过期）：[`docs/ethercat-improvement-plan.md`](docs/ethercat-improvement-plan.md)
- 位移串口与查询帧核对：[`docs/serial-displacement-check.md`](docs/serial-displacement-check.md)
- 过期配置与旧材料：[`docs/history/`](docs/history/README.md)，不要用于运行
- `modbus文档.md` 是早期 Modbus 资料，不代表当前 EtherCAT 主路径

本仓库默认分支 `master` 仍是原来的界面程序。请在带 `ethercat` 后缀的分支上使用本说明。
