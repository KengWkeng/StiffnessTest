# 最后一项针对性修复：配置失配后的停止收尾

基线1b349da9df0eb3153fb0327bcaa23ad16bd784dd；唯一modular工作树/ethercat-qt6-modular分支。不扩功能，不改既有core、worker、UI、配置模型或target结构。

## 核实与最小修复

已核实原OfflineMotionBackend.cpp:132–136对所有状态重复校验配置哈希：Active因配置变化取消成Stopping后，下一次complete仍走cancel，而cancel拒绝已Stopping，导致不能终态/轮换；同时无条件用统一InvalidArgument覆写真实取消错误。

先加入回归再改后端，原代码确实失败：`baseline-expected-failure.log`记录fault=0在持续新配置下返回Rejected/InvalidArgument，失败断言为应安全进入停止终态。它是预期red证据，不是最终回归失败。

只调整completeSimulation：
- 已由核心确认Stopping时绕过“继续原目标”的配置哈希门禁，仅终结停止票据；不规划/不采样原轨迹，不要求旧配置，也不把新配置用于执行原目标。
- 非Stopping配置失配仍先cancel。只有cancel成功才返回原有配置拒绝说明；真实失败原样保留status/reason、ID和实际核心状态，可重试。
- Stopping→Completed事件文字明确是stop finalized/original target not completed；Completed在这里是**软件停止票据终态**，不是目标到位或实测完成。数学目标终点始终为空，hardwareFeedbackValid/synchronizedTiming均false。

## 新回归（实际后端→私有桥→核心回执/命令表）

三条路径均从双轴提交开始，用已有Completed转换故障注入停留Active，再切换到**缺少已确认限值的新配置**，不恢复旧配置：
1. Active→配置变化→Stopping→Completed→安全session轮换。
2. 首次Active→Stopping注入失败，断言Faulted及原始TEST injected transition failure保留、表仍Active、不能轮换；重试成功后同上收尾。
3. Stopping→Completed注入失败，断言表/本地仍Stopping、原错误保留、不能轮换；同一新配置重试终态后轮换。

每条均验证原票据ID/session/配置SHA不被新配置覆盖、无数学端点/无有效硬件反馈。轮换后用相同新配置提交新目标仍因未知限值拒绝，不能把停止收尾放行误当运动许可。既有Runner反馈计数仍为0。此处端到端仅指软件后端到核心，不是GUI/设备测试。

## owner与回执约束

OfflineMotionBackend是单一外部串行owner，独占其私有bridge/service/client，一次submit或cancel只发送一个信封并同步消费对应的唯一回执。acknowledge不是任意多信封复用的分发器，不得并发调用或旁路注入raw命令，不得把同一个raw service/client与backend混用。独立使用raw MotionService的调用方必须持续取走**全部**回执；回执满会产生背压，轮换仍要求队列空、回执排空、全部表项终态。本轮没有改这些稳定协议或加跨线程保证。

## 最终验证

Qt6.8.2双target完整clean build/链接通过。QT_FATAL_WARNINGS=1针对回归1/1通过、完整18/18通过，全部各重复5次（90次执行）通过。模拟业务从691增至755项断言；容量719、companion117（含真实worker销毁计数/QPointer证据）、配置/规划/假传输均通过。纯core另行clean -Wall -Wextra -Werror通过。主程序编译仍只有原Charts六处弃用警告，不混称零编译警告。

`targeted.log`、`ctest.log`中CONFIG_STOP_CANCEL_ERROR保留注入Faulted原文；CONFIG_STOP_FINAL三例均Completed、endpoints=0、hardwareFeedbackValid=0，CONFIG_STOP_ROTATED三例通过。`build.log`、`repeat.log`、`pure-core-werror.log`保留完整输出。`audit.log`核对0597/1b UI字节、未动的配置/worker/DataRecorder、双关闭策略、默认DisabledTransport、CMake实际依赖和生产nm隔离，且实际生产二进制含新stop-finalization标识。`changed-since-1b.txt`列本轮精确文件。

验证期间还发现三个在改文件回到1b字节，导致一次全量回归运行了新测试/旧后端而失败，保留source-reverted-build.log和source-reverted-failure.log，不归因修改者、也不把这轮算作修复后结果。确认三个文件均为纯基线（无其他未合并改动）后，仅重放本轮差异，重新clean构建并验证；source-before-build.sha256及source-consistency.log确认最终运行前后源码完全一致。

本次会话初始box缺失cmake/编译器/Qt开发包（不是代码失败），见environment-missing-buildtools.log；只在box恢复构建依赖，toolchain-restore.log保留规范化换行的包管理输出，toolchain-restore.log.gz保留原始终端字节，未修改硬件权限或用户机。正式baseline与最终构建均在恢复后运行。未运行GUI、真实CLI、总线、用户机、部署或push。真实IgH/PDO/WKC/实时执行/编码器反馈/联锁仍缺，本修复不是现场验收。

复现：cmake -S . -B build-offline -DBUILD_TESTING=ON；cmake --build build-offline --clean-first -j4；QT_FATAL_WARNINGS=1 ctest --test-dir build-offline -R '^simulated_business$' -V --output-on-failure；QT_FATAL_WARNINGS=1 ctest --test-dir build-offline -V --output-on-failure；QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --repeat until-fail:5 --output-on-failure。
