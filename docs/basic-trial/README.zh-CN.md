# 基本离线试用版（TEST_SIMULATION）

本版不连接硬件。原 Qt6 主界面布局文件未改；没有调试 dock 或第二套规划输入。
模拟假设单独保存在 `configs/TEST_SIMULATION-basic.json`，**不要覆盖现场 observed 配置**。
真实 IgH 执行、硬件反馈、联锁、双轴同步、自动力控/自动实验、硬件回零/置零均未实现/仍拒绝。

## 入口与依赖

从工程根目录构建：

```sh
cmake -S . -B build-offline -DBUILD_TESTING=ON
cmake --build build-offline -j4
QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --output-on-failure
```

Qt >=6.5（本箱6.8.2），Core/Widgets/SerialBus/Charts及对应平台插件；C++17、CMake>=3.19。
不需要 ethercat CLI、主站、sudo 或串口。**禁止开启任何真实策略。**

* 主程序：`build-offline/StiffnessTest`
* 附加工具：`build-offline/tools/ethercat-diagnostics/EthercatDiagnostics`
* 两者都手动加载：`configs/TEST_SIMULATION-basic.json`
* 不自动打开配置、不自动连接；失败不会自动切模拟。

## 启动入口修正（实际GUI烟测发现顶部入口不可达）

启动后左上角正常菜单 **文件(F)** 始终提供入口，不依赖顶部右侧按钮、滚动或状态栏：

* **文件→加载配置…：Ctrl+O**（Alt+F 可展开文件菜单）
* **文件→连接当前配置：Ctrl+K**
* **文件→模拟日志：Ctrl+L**

原顶部按钮保留；三项action共用原有加载/连接槽和日志查看窗，没有另一套业务逻辑。
菜单旁只读提示明确显示未连接或“离线模拟 TEST_SIMULATION”，不改变真实策略。
源码核对确认旧版按钮和槽确实存在；5561ba5没有文件菜单或这三个快捷键。
实际父烟测截图中入口不可见，不能凭后台调用或本箱普通窗口坐标声称父屏幕可达。
本次仅补菜单入口，不归因猜测缩放/高度，也不修改mainwindow.ui布局、工具、motion或数值算法。

## 主程序：可点的最短流程

1. 启动主程序，按 **Ctrl+O**（或左上角文件→加载配置…），选择上面的 TEST_SIMULATION 文件。
2. 菜单旁/标题必须出现“离线模拟 TEST_SIMULATION”；按 **Ctrl+K**（文件→连接当前配置）。加载本身不自动连接。
3. 保持 PREP 页；M1 目标填 `0.5000 mm`，点原 **“移动 M1”**。
4. 原电机1位置标签显示 **“模拟参考”**，逐拍变化；底部显示“参考轨迹完成（非实测到位）”。
   在逐拍输出并成功调用虚拟 apply 后才完成，不根据定时器直接填终点。完成后可另填 `-0.2500 mm` 再点移动。
5. 按 **Ctrl+L**（文件→模拟日志）打开独立窗口，顶部可复制后台文件完整路径。关闭/隐藏该窗口不停止写盘；原状态栏按钮也保留。
6. 停止测试：填 `2 mm`、点移动，过程中点原 **“急停”**。参考冻结，不继续走终点。
   显示 Stopping，等待本次虚拟轨迹期限+约350ms的逻辑期限后收为 Faulted（刻意不冒充真实停稳/Completed）。
   **取消/故障后不推断速度已归零，必须显式再按Ctrl+K重建模拟起点0**；运行/Stopping时不能重新连接或换配置。
7. 点“移动 M2”会明确拒绝。MANUAL/AUTO仍遵守原来的零点门控，不宣称双轴/自动实验可用。
   超出 ±10 mm 的目标会被配置规划明确拒绝；不要把拒绝当硬件故障。

模拟：轴0假定1000counts/mm、origin100、方向+1；s_curve，v=2mm/s、a=4mm/s²、j=16mm/s³、范围±10mm。
这些是软件假设，**不是现场标定**。虚拟拍10ms只演示参考流，不是实时调度保证；GUI延迟不追赶dt。
反馈源固定在本次合成起点，仅独立刷新序号/虚拟单调时间，不回显命令为测量；参考位置不写入原硬件位置缓存/就绪状态。
每个已终态的新按钮命令显式建立新软件epoch（旧票据终态、回执排空后轮换），序号/虚拟时钟从该epoch重新开始。
`hardwareFeedbackValid` 始终 false，数学参考完成不等于反馈跟随或实测到位。

## 附加工具：双路假采集

1. 启动 EthercatDiagnostics，文件→加载配置→同一个 TEST_SIMULATION 文件。
2. 标题必须出现“离线模拟 TEST_SIMULATION”；进入 **“原始量采集”** 页。
3. 点 **“开始只读采集并记录CSV…”**，选择一个**不存在**的新CSV文件名。
4. 看到两路更新：channel0/int16 合成raw约100±20；channel1/float32合成raw约1.25±0.25；来源明确TEST_SIMULATION。
5. 菜单 **“日志窗口”** 打开独立事件日志；关闭它后等数秒，CSV仍应增长。
6. 点 **“停止采集”**。表中值随停止失效；用文本/表格工具检查刚选的CSV。
7. 正常关主工具窗口，后台取消在途假请求、关闭CSV/事件文件并回收线程。不要强杀作为正常退出方式。

仅配置 `rawDiagnostic.transport=test_simulation` 且显式TEST_SIMULATION/合成假设标记才选 fake。
默认/现场配置仍是 DisabledTransport，**没有真CLI fallback**。FakeTransport在worker线程创建，复用Session身份/格式/CSV校验和原有停止收尾路径。
CSV列 `transportSource=TEST_SIMULATION`，`newtons`为空，`cyclicFeedbackValid=false`，源年龄未知；不填有效N/实测采样信息。

## 文件规则

* 主程序事件日志：Qt `AppLocalDataLocation` 下 `simulation-UUID.log`；Linux通常为
  `${XDG_DATA_HOME:-~/.local/share}/刚度测试控制系统/simulation-UUID.log`，以独立日志窗口显示的完整路径为准。
* 附加工具事件：`${XDG_DATA_HOME:-~/.local/share}/StiffnessTest/EthercatDiagnostics/events-UUID.log`，窗口可查。
* 诊断CSV：用户明确选的新路径。事件文件和CSV均NewOnly，不覆盖既有文件；逐条flush。
* 主程序记录器worker后台写事件；关闭日志窗只隐藏查看器；退出时先停虚拟定时器，再排空队列、关闭文件、join已有记录器线程。
* 后台文件不可写时不再允许发起模拟输出，并显示错误。

## 验证与交付边界

`basic_gui_paths` 通过原按钮所调用的真实 ExperimentRunner 方法、QTimer、默认DiagnosticController/worker到模拟结果、CSV和事件文件，检查：
未选模式拒绝；单轴逐拍与配置限值；硬件位置/就绪未更新；不支持轴/同步/自动拒绝；停止冻结无终点/取消后拒绝隐式重启；双路变动raw/float与正常worker收尾。
它是无窗口应用级自动回归，**不是人工GUI验收**。请协调者按上述流程做一次实际GUI烟测；不要拿核心测试冒充按钮验收。

## 打包/整合

仅交本提交源码、上述两个构建产物（及本机匹配的Qt依赖）、独立模拟配置和本说明。
平台打包/用户机入口由arm统一处理；不覆盖旧工程/旧进程/现场JSON，不并发部署、不另起运行实例。
构建与自动回归证据在本目录相邻 `build.log`、`ctest.log`；实际样本路径见 `application-paths.log`。
本基本版交付后停下，等待用户实测反馈；不要继续自发扩展。


## 本次入口阻断的补测范围

`mainwindow_entry`是QApplication/QWidget离屏自动回归，不是Runner-only测试：
在1280×800视口内验证可见文件菜单/下拉条目，通过Ctrl+O打开真实文件对话框并选择JSON，
Ctrl+K连接，再鼠标点击原M1/急停按钮，观察参考逐拍/完成/冻结；Ctrl+L开日志窗并关闭后继续模拟。
离屏插件仅允许已知的窗口管理能力提示，其它Qt警告仍判失败。
它不冒充真人桌面烟测；父协调者只需用上述快捷键继续同一次入口阻断补测。

独立工具已由父实际GUI烟测通过（CSV `/workspace/basic-trial-gui-20261121-2325.csv`，159行）；
此补丁不改工具，也不重做该段烟测。入口修正证据见 `docs/entry-fix/`。
