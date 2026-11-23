# StiffnessTest EtherCAT 版本

这是刚度测试控制系统的 **EtherCAT 版本**分支说明，不是仓库默认 `master` 上的原 Modbus 电机/力传感器版本。

当前现场设备约定：

- 一台乐创 LC10E 伺服，CiA402 CSP（别名 `1`）
- 一块 EC3A-AE0830 模拟量输入，力通道 0/1（别名 `0`，需结合物理位置寻址）
- 位移仍走 Modbus RTU，**当前推荐硬件配置里位移是禁用的**

电机与力采集以 EtherCAT 为主路径；旧的 Modbus 电机、Modbus 力传感器代码已从本分支源码中删除。安全限位/超力仍只留空接口，现场驱动器没有 STO。

用户于 2026-11-23 试用后反馈「现在这一版本基本可用」。这是试用反馈，**不表示使能、运动、快停斜坡和实时性能已经全部验证通过**。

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
| `config/config.ethercat.hardware-enabled.json` | 单轴+IO，允许你手动点使能后做运动测试 |
| `config/config.ethercat.hardware-readonly.json` | 只连接和读数，拒绝使能 |
| `config/config.ethercat.offline.json` | 离线界面冒烟，不申请主站 |

配置里的速度、加速度、加加速度是**软件限幅**，不是已经验证过的机械参数，不能当成安全行程或物理标定。轴单位在未填写 `countsPerUnit` 时为编码器 **counts**，界面数值不要当成毫米。

日志目录由配置中的 `logDir`（默认为相对路径 `logs/sessions`）或环境变量 `STIFFNESS_LOG_DIR` 决定。会话文件名带 CST 时间戳和 `mono_ns`。诊断写入日志文件，不在界面上增加调试信息。

## 连接、使能与急停

- 「连接设备」按钮始终可点：空闲时连接，连接中再点取消，已连接时断开，断开中显示「正在断开」且连点不重入。取消会贯穿申请主站、配置、激活、等待 OP 和重试。清理完成前不会开新会话。
- 只有「加载配置」在连接、运行或清理时变灰，主站释放并回到空闲后恢复。
- 准备页和手动页的分组标题为「硬件调试」，按钮排成上下两行（每行三个）：使能全部电机 / 取消使能全部电机 / 解除快停；设置零点 / 力传感器置零 / 位移传感器清零。使能与取消使能操作 CiA402 状态机（取消使能使用 Shutdown `0x0006`）。
- 「急停」保持独立，目标是 CiA402 快停（PDO 锁存控制字 `0x0002`，并并行发邮箱 SDO）。**这不是 STO**，也不保证硬实时刹停。解除快停后不会自动再使能。

## 已验证与未验证（请以 `docs/HOST_TEST.md` 为准）

已在本机做过：IgH 开/关两种构建；核心与会话（模拟）测试；离线 offscreen GUI 测试；同一 MainWindow 下用只读配置做真实连接 / 取消 / 断开 / 再连接（未使能、未运动）。独立进程只读探测曾进入 OP，能读编码器和 IO，CSP 回读为 8。

**尚未由你在可见窗口里完成确认**：使能、运动、快停斜坡与状态灯手测。伺服偶发停在 PREOP（IO 已进 OP）的根因尚未完全定位。进入 OP 后仍可能出现少量 WKC 不完整，不能当成实时指标已达标。位移总线未作为本版本联调对象。

## 文档

- 现行本机说明：[`docs/HOST_TEST.md`](docs/HOST_TEST.md)
- 重构与实施状态（文首为现行说明，文末 12:47 分析原稿已过期）：[`docs/ethercat-improvement-plan.md`](docs/ethercat-improvement-plan.md)
- 过期配置与旧材料：[`docs/history/`](docs/history/README.md)，不要用于运行
- `modbus文档.md` 是早期 Modbus 资料，不代表当前 EtherCAT 主路径

本仓库默认分支 `master` 仍是原来的界面程序。请在带 `ethercat` 后缀的分支上使用本说明。
