# 第三轮：离线缺陷修复冻结（相对493180b）

唯一工作树 `/workspace/StiffnessTest-qt6-modular`，分支 `ethercat-qt6-modular`；延续原实现，不动旧树。本轮未运行GUI、真实CLI、总线、用户机、部署或push。默认真实访问仍双重关闭，模拟仍须显式选择，反馈有效性恒false。

## 已核实，而非照抄审查断言

1. **起点误消费属实**：493180b的OfflineMotionBackend.cpp:50–55先清起点再拒绝模式/Accepted。现在模式和任意非终态pending先拒绝，保留下一次显式起点。其余业务/配置/规划/容量验证尝试统一消费；取消及成功session轮换也清空，失败后必须重新给起点。测试用0.25mm新起点验证忙拒绝不丢失，并验证空轴组失败会消费。
2. **有限表耗尽且拒绝丢失属实**：原表32项终态不释放，MotionService.cpp:24/49弹队列后忽略receive结果。原业务第33次并非一定假Accepted：旧适配随后transition找不到ID，会返回InvalidArgument/Rejected，丢失真实QueueFull原因；不能把“可能本地Accepted”当作已观察事实。当前增加不覆盖的有界回执、原子接收和显式安全轮换，见下。
3. **完成错误分支属实**：原OfflineMotionBackend.cpp:107–112在核心Completed失败时仍先填数学终点、再无条件写本地Completed。现在每次读取表状态，仅转换成功后填终点；Active/Completed故障注入证明本地状态与表一致、端点为空且可重试。Active取消是Stopping，不伪报Cancelled；显式停止收尾不返回原目标数学终点。
4. **未证实worker泄漏**：Qt finished→deleteLater链保留，没有因事件循环退出而盲目moveToThread或改parent。新证据直接连接实际worker的QObject::destroyed，并在join后检查原子计数1和QPointer空；不是仅检查transport析构。DataRecorder/QFile本轮完全不动。

原始代码行摘录见 `verified-review.txt`，新回归和真实日志见下。错误注入只证明软件错误处理，不是现场故障或真实运动证据。

## 接收与容量策略

- 队列、命令表、回执各固定32项，不无界增长，不覆盖活动项。submit成功只代表入队；业务必须拿到成功接收回执，再成功转换Accepted，才报告Accepted。
- 先peek最多8个就绪信封，普通命令在表副本预演；任一拒绝，整批普通命令不入表，每条都有明确结果。控制命令仍单独执行；同批新命令先接收再取消，避免取消抢跑。应用双轴组一直只占一个信封，任一轴规划失败不提交。
- 回执满时保留原队列，排空后再处理，不先弹出/丢票据。即便背压，也处理已入表票据过期和独立保护停止锁存。汇总Result不代替逐条回执；回执state是该次接收/控制结果，后续状态仍查表。
- 同epoch终态墓碑保留，重复ID拒绝。只有队列空、回执已取走、表全终态才能显式rotateTerminalSession/Runner::rotateSimulationSession，清固定表并递增epoch；旧client普通/取消命令拒绝，新client才有效。epoch溢出拒绝，不默默覆盖。旧epoch表/历史不跨轮换保存。
- 第33/65次明确QueueFull，调用方明确轮换并重新提供起点后继续；测试完成96条双轴命令及96条纯core生命周期，不是单纯提高阈值。
- 这些API要求同一外部串行owner；覆盖的是入队/表/回执容量之间的逻辑竞争，不提供多生产者线程安全/无锁IPC，也不是跨多个周期或任意多信封的分布式事务。普通原子批上限8，保留原槽位扫描顺序，不声称严格FIFO。
- 历史事件环原有覆盖最旧事件策略未改，不可拿它充当不丢接收回执；回执独立且不覆盖。原低层bumpEpoch不是容量恢复入口。

## 回归与复现

```sh
cmake -S . -B build-offline -DBUILD_TESTING=ON
cmake --build build-offline --clean-first -j4
QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --output-on-failure -V
QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --repeat until-fail:5 --output-on-failure
make -C motion clean
make -C motion -j4 test
python3 docs/validation-round3/audit.py
```

Qt6.8.2，生产StiffnessTest及独立EthercatDiagnostics完整clean build/链接；编译只有原mainwindow Charts的6处弃用警告，未把它们混称零编译警告。QT_FATAL_WARNINGS=1针对运行时Qt warning，全部18/18通过，并全套重复5遍（90次执行）。纯core独立clean编译使用-Wall -Wextra -Werror，不依赖Qt/IgH。

- 容量协议719项断言：96次生命周期、终态重放、31+2槽竞争的整批拒绝、队列满、回执满不消费、满表仍取消、同批接收后取消、旧session普通/取消拒绝、背压仍过期、非终态/未取回执/未来队列分别禁止轮换。
- 模拟业务691项：原Runner配置→规划→回执→Accepted/完成/取消；新增忙提交起点、验证失败消费、状态故障注入、96条双轴/33和65满表拒绝、明确轮换、核心/本地状态一致、feedback=false。配置缺失/未确认换算/旧缓存起点仍拒绝；规划kind/v/a/j继续唯一取自校验配置。
- companion117项：正常异步收尾、非窗口立即delete且排空200条、在途取消delete、无主循环join、0ms超时false后重试。日志WORKER_DESTROYED_EVIDENCE逐项打印实际destroyedCount=1、QPointerNull=1。QPointer不在销毁并发期间读取；超时不销毁运行QThread、不强杀。
- 既有桥37、配置43、规划3060、fake诊断471等均回归。EXPECTED_OFFLINE_STATUS和注入失败是预期拒绝，不是测试失败或实机结果。

审计脚本首次误将工具开关名当成enabled而非realCliEnabled，断言失败保存在`audit-initial-failure.log`；只修正审计变量名，未更改任何权限开关；环境没有可选pkg-config的第二次取版本失败另存`audit-environment-failure.log`，最终改读本次CMake实际Qt版本元数据，不安装任何组件，`audit.log`通过。这两项是审计脚本/环境问题，不是运动回归失败。

证据：`build.log`、`ctest.log`、`repeat.log`、`pure-core-werror.log`；`dependency-audit.txt`为CMake file-api/nm/包含证据；`ui-and-recorder.txt`比较原0597、b8、493三基线的UI字节及本轮DataRecorder；`environment.txt`标记北京时间/Asia-Shanghai；三份changed-since清单包含本轮文档自身。

## 保持边界与剩余缺项

mainwindow.ui/.h、main.cpp、logo资源保持原0597字节；mainwindow.cpp本轮也未动，没有新增控件/布局。未启动GUI，所以字节证据不冒充GUI人工视觉验收。生产仍不链接diagnostic/tools；共享配置不反向依赖诊断，新增生命周期证据仅在独立工具。

这仍是配置约束下的显式离线数学规划/票据协议，hardwareFeedbackValid=false、synchronizedTiming=false，不回写反馈、不发真实到位信号、不调用真实MotorCoordinator执行。真实IgH/PDO/WKC、实时执行/时钟、轴间同步、新鲜编码器/力反馈、使能联锁/标定及完整力控试验A/B状态机均未交付。配置未知值不补假值，离线总闸继续拒绝Modbus与EtherCAT真实连接，工具仍默认DisabledTransport。

健康fake取消/文件排空可join，不保证永久卡住的真实I/O既有限等待又无损回收；超时诚实false，异常析构仍有告警/保留自收尾边界。未为该边界强杀、增加权限或扩展真实执行器。不能称为完整运动替换或现场调通。
