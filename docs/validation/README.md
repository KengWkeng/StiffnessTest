# 离线验证记录

环境时间以 `environment.txt` 的 Asia/Shanghai 为准；Qt6.8.2 / GCC14.2 / CMake3.31。未启动GUI、真实CLI或用户机程序。

最终验证：

1. `cmake -S . -B build-offline -DBUILD_TESTING=ON` → `configure.log`。
2. `cmake --build build-offline --clean-first -j4` → `build.log`，退出0；包含 StiffnessTest 和 EthercatDiagnostics 的完整编译/链接。保留原Qt Charts API造成6处弃用警告，无新增编译错误。
3. `QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --output-on-failure -V` → `ctest.log`，16/16通过。
4. `QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --repeat until-fail:5 --output-on-failure` → `repeat.log`，全部16项连续5次通过，共80次执行。
5. `ui-baseline.txt` → 与0597f052逐字节比较和SHA256；mainwindow.ui / mainwindow.h / main.cpp及图标保持不变。
6. `target-dependencies.txt` → CMake file-api依赖/包含路径审计、生产可执行文件与纯core符号检查，证明生产不链接附加诊断。
7. `changed-files.txt` → 相对0597f052的全部文件清单。

测试含：7套纯motion（204项断言）、业务桥（37项）、配置/就绪模型、两个配置下的runner入口拒绝与合成规划接线、raw Session（471项）、配置规划（3060项）及worker线程/日志生命周期（79项）。TEST_SIMULATION只说明离线行为通过，不说明传感器信号、有效N或IgH执行已通。

`*-failure.log`仅为开发中已修复的历史失败，分别为桥测试包含目录和fake整数输出语法；不得把历史失败当最终结果，也不隐藏它们。最终结果以 `build.log` / `ctest.log` / `repeat.log` 为准。

完整真实执行尚未接入，具体代码边界和缺项见 `../raw-diagnostic-and-planning.md`。
