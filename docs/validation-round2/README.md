# 第二轮：业务模拟协议与收尾收敛

基于b8efab950dd156902c0370b8b813f23d8c8c50a8，在唯一ethercat-qt6-modular工作树继续。没有新开实现流或修改旧树。

## 实际调用链

原业务 `ExperimentRunner::moveMotor(index,targetMm,旧speed)` / `syncMoveToPosition(targetMm,旧speed)` → 显式选择的 `OfflineMotionBackend` → `ConfiguredMotionPlanning::prepareMillimetres` → 纯core规划器 → `StiffnessMotionBridge::client().submit` / 命令表Accepted → 显式 `completeSimulatedMove`（数学终点）或 `cancelSimulatedMove`（经MotionClient取消并确认表状态）。生产目标现真实链接纯bridge，不链接诊断工具。

模式默认为Disabled，配置文件和连接按钮都不会自动开启模拟。调用方必须先selectOfflineMotionMode(ExplicitSimulation)，再显式提供setSimulationStartPositions；起点按完整配置SHA256绑定、每次提交消耗，缺轴/未知起点/配置变化/未知换算或限值拒绝。旧UI speed参数被忽略，不能覆盖配置v/a/j。任何部分规划失败都不发半组票据。

结果结构分开给出source=TEST_SIMULATION、配置SHA256、commandId、核心CommandState、轨迹及simulatedEndpointsMm；hardwareFeedbackValid恒false。数学完成不是实测到位，不发motorPositionUpdated/loadCellUpdated/targetReached，不写旧反馈缓存或自动实验日志，不修改硬件就绪状态。

syncMove仅提交双轴原子模拟票据，本轮没有周期时钟推进、轴间时间缩放或真实同步执行，synchronizedTiming=false。自动试验整套状态机、力控阶段A/B没有模拟接线；仍明确拒绝，不能将本轮说成完整运动后端替换。真实IgH、PDO/WKC、新鲜编码器反馈、使能/联锁/CSP仍缺。

## 审查项

- 主窗连接处理按EtherCAT/IgH与旧Modbus配置路由显示拒绝原因；离线策略继续拒绝两者，不回退或隐式启用模拟。布局、main.cpp、mainwindow.h/.ui字节边界保持。
- 工具默认创建DisabledTransport，不构造真实CliTransport；独立DiagnosticAccessPolicy与生产HardwareAccessPolicy分离，真实入口均关闭。
- controller普通析构不再只发异步shutdown，健康worker取消/排空后有限join；新增shutdownAndWait供没有主事件循环的收尾。正常窗口退出仍异步。
- 任意传输/磁盘永久卡住时不能承诺既有界等待又无损join。超时返回false，不强杀或跨线程析构；异常析构告警并保留自收尾链。详见工具README，不把超时当成功。
- DataRecorder本轮保持不变。

## 验证

最终命令、版本、哈希和依赖证据在本目录。所有测试使用QCoreApplication，不启动GUI、真实CLI或访问用户机/总线；未部署或push。旧validation目录记录的是b8那一轮，不替代本轮证据。build-initial-failure.log为已修复的编译调用参数错误，最终以build.log和ctest.log为准。

最终结果：Qt6.8.2双target完整clean build成功；仅原版Charts API的6处弃用警告。QT_FATAL_WARNINGS=1下17/17通过，全部连续重复5次（85次执行）通过。模拟业务76项断言、companion收尾108项、原有规划3060项及raw471项均通过；ctest.log中的EXPECTED_OFFLINE_STATUS是预期失败证据，不是测试失败。

重现命令：cmake -S . -B build-offline -DBUILD_TESTING=ON；cmake --build build-offline --clean-first -j4；QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --output-on-failure -V；QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --repeat until-fail:5 --output-on-failure。

模拟选择只提供Runner编程接口/测试入口，没有新增模拟GUI控件或连接失败自动回退。QCoreApplication对象存在，但直接析构/显式join期间不派发主事件循环；不能据此宣称GUI手动操作已验收。

文件：build.log / ctest.log / repeat.log为最终完整输出；dependency-audit.txt为目标/nm证据，ui-and-recorder.txt为字节证据；changed-since-b8.txt与changed-since-0597.txt为两套基线清单。
