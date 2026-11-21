# EtherCAT 配置和诊断附加工具（离线交付）

独立 `EthercatDiagnostics` 可执行目标，不在主程序添加dock、规划输入框或新CSP控件。Qt6主程序和本工具不互相链接。

- 加载并校验schema1/2设备清单；只编辑schema2规划副本，未知值保持null，只能另存新文件。
- 算法/单位/vmax/amax/jmax/机械限位只有已保存配置一个来源。这里的输入框是配置编辑器，不是即时运动入口；不编辑现场身份或伪造机械核验。
- 独立日志窗口只订阅通知，关闭/隐藏不停止后台写盘；屏幕最多5000行，完整文件不依赖窗口。
- worker线程创建并持有Transport、Session、QTimer、CSV及事件QFile；UI不执行采集或日志写入。事件日志使用Asia/Shanghai，CSV保留明确标名的UTC接收时刻及会话单调时钟。
- 关闭工具异步停止新请求、撤销在途传输、关闭CSV、排空排队事件、flush文件、退出并join线程；不发设备停止/控制字。
- 通知超过128条未消费时停止诊断，避免GUI队列无界增长；日志写入失败也停止，不以丢日志维持采集。

**当前是真正的离线软件版本。** 默认显式使用`DisabledTransport`；独立工具的`DiagnosticAccessPolicy::realCliEnabled=false`也在CLI启动QProcess之前拒绝（不依赖生产运动策略）；不会执行真实 `ethercat`、串口或自动重连。界面编译已验证，未启动GUI。构造默认控制器不自动读取设备，模板rawDiagnostic策略未配置也拒绝开始。真实只读入口尚未开放，不是传感器调通交付。

测试使用工厂注入fake，仍走相同配置/身份/对象/文件路径。CSV附加 `transportSource=TEST_SIMULATION`，事件文件也写明测试传输来源。两路值仅为合成测试数据，不是现场结果。

## 构建与回归

从仓库根执行：

```sh
cmake -S . -B build-offline -DBUILD_TESTING=ON
cmake --build build-offline -j4
QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --output-on-failure
```

也可独立配置此目录。`test_diagnostic_companion`只使用QCoreApplication，不创建窗口或外部进程，覆盖配置事务/锁/保存、不覆盖CSV、双路fake、查看器解除订阅后持续落盘、异步取消、UI线程心跳、错误CSV、文档销毁、退出排空及线程归属。源码中的软件策略不是硬件STO，不能约束其他进程。

## 非窗口销毁和有界收尾

正常closeEvent仍异步收尾，不让GUI等待文件I/O。普通QObject析构也请求worker排空，并最多等待3000ms join；无主GUI事件循环时不依赖GUI派发finished来完成worker文件关闭或删除。显式`shutdownAndWait(timeoutMs)`返回实际join结果，超时后拒绝新请求，可继续调用收尾；不会terminate或跨线程删除worker。若工厂违反取消约定、底层文件I/O永久卡住或线程尾部永不退出，不能在有限时间同时保证无损flush/join；返回false，析构超时打印告警并保留异步自收尾对象。无事件循环且永久卡住时不能承诺回收句柄，调用者应先检查显式收尾结果，不得宣称成功退出。这一异常边界没有以强杀线程掩盖。

新增测试验证默认DisabledTransport、立即普通delete排空200条记录、在途异步取消后delete、无主循环显式join，以及0ms超时返回false后3000ms重试成功。DataRecorder本轮未改写。

第三轮未因finished→deleteLater盲目改归属：保留Qt支持的回收链。新增存活于controller之外的证据对象，连接**实际worker的QObject::destroyed**累加原子计数，并保存QPointer。测试只在成功join/已观察shutdownFinished后检查destroyedCount==1且QPointer为空；涵盖正常异步退出、非窗口立即delete（排空200条）、在途delete、无主循环join、超时false后重试成功。此证据不以transport析构冒充worker析构；DataRecorder/QFile保持不动。详见 `../../docs/validation-round3/`。
