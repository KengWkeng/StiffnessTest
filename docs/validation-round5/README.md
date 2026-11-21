# 第五轮：仅显式synthetic单轴tick切片（基线40471e1）

## 范围和可表达性
只修改`motion/include/motion/simulated_runtime.h`、`motion/src/simulated_runtime.cpp`、`motion/tests/test_virtual_cycle.cpp`及本目录。复用`MotionService/CommandEnvelope/CommandTable`、`TrajectoryPlayer/InitialCommandState`、`IAxis/AxisFeedback`、`VirtualClock`、`constrainGroup/SafetySupervisor`。没有改核心协议/接口、Backend/Runner、配置源、GUI或真实策略。既有类型足够表达本段数学参考/假I/O结果；新增报告只属于具体`SimulatedRuntime`，不冒充真实运行时接口。

`submitPrepared(envelope, initial)`只绑定外部已prepare/load的片段并入队；Ok不是Accepted。必须使用本runtime的`takeReceipt`消费入表回执，随后tick先校验，Received→Accepted，尝试apply，成功才Active。新绑定前旧入口/回执必须排空，避免同ID旧回执误认。完成状态以原表为准；完成并无另造一个终态回执协议。

## owner、数据流和来源
- 同一个串行owner在装配后独占service/player/axis；借用对象覆盖使用期，所有装配操作在绑定前完成，运行期间不替换指针/限值/片段。不承诺跨线程安全，不能同时使用Backend同步ack、raw service ingest/takeReceipt或另一client。测试中raw表仅观察/显式故障注入；service轮换检查在runtime最后使用之后，同一owner执行。
- 非阻塞固定容量路径：脚本独立更新IAxis反馈→虚拟时钟→service有界入表→独立反馈校验→player副本试算→原组限幅/安全裁决→单轴apply→成功才提交副本/lastOutput→发布快照。tick不调用Qt、文件、等待或堆分配；测试在每拍包围new/new[]计数。没有线程/定时器/文件输出，也没有真实统一PDO send或时延测量。
- 来源固定标识`TEST_SYNTHETIC_TICK`。测试用独立`ScriptedAxis`，apply即使成功也不修改反馈，qAct持续0而qCmd沿参考变化。没有使用旧`SimulatedAxis`的命令回显充当测量。IAxis装配本身是owner契约，不具备物理来源鉴别/授权功能；本slice严禁装配硬件I/O。
- `lastTick`分开result、ingressResult、outputResult、commandStateValid、feedbackAccepted、outputAttempted、outputApplied、referenceFinished/frozen、constraintMethod/Scale。`lastOutput`只保留最后成功apply；`lastOutputResult`保留最近一次尝试结果，未尝试拍不会洗掉原错误。apply失败可能已有副作用，绝不声称回滚真实输出。
- `hardwareFeedbackValid`恒false。假的busValid/operational/enabled402只是测试门控，不能解释为真实WC/402或驱动应答。原Snapshot.valid只是复制通道有效；qAct是synthetic数据，不得据此解锁硬件/驱动业务实测。未接入GUI/Backend。

## 明确拒绝/停止策略
- 必须显式给出正的反馈最大年龄；没有现场默认值。源seq必须非0，首次允许timestamp=0（仅新鲜时）。同一单调时钟域：timestamp不得负/未来，实际年龄由observed-timestamp算，不能信源自报age=0；负age拒绝。后续seq和timestamp都严格递增，相同/倒退/uint64回绕拒绝，不猜测回绕。重新建来源基线需结束使用期、排空会话并显式重建runtime；不能热复位自动续跑。
- 任意迟到/跳拍、dt≤0、无效clock先拒绝，不调用apply、不推进player，不把下拍dt追赶进轨迹。输入q/v/总线/假ready/速度来源无效也拒绝。反馈和显式初态q/v/a必须与片段起点完全一致；未知初始位置不拿缓存0补。
- 只接受配置代数/票据kind匹配的已准备片段；组q/v/a限值须原样来自该片段。线性比例须有限且正，方向±1、零点有限、CSP能力、显式初态有效；0比例、NaN参考、整数计数溢出等拒绝。这里所有数值是测试夹具显式假值，不是填补现场标定。真实标定仍未知且不可由本接口证明。
- 双轴/多轴一律在任何apply前整组拒绝；没有双轴同步或组发送原子性。单轴成功也不叫组原子。
- 有意义的限幅拒绝并冻结试算，不做重定时。首次回归发现浮点有限差分在精确amax边界产生舍入级Limited；最终只接受scale与q变化均在64×double-epsilon相对界内的舍入结果，仍发送核心实际constrained值、不放宽限值，报告保留Limited和SafetyVerdict::Limit，绝不改标Allow。其它Limited/Held均零apply拒绝；有负例回归。
- Active取消进入Stopping后仅逻辑Hold/冻结：不从未知反馈生成伪Hold目标、不发目标终点、不宣称实测停止。此段不实现停止确认/减速收尾；保留原过期处理，不能主动把Stopping完成。取消转换失败保留ingress/回执错误，冻结且Faulted，不继续原目标。
- apply失败：保存上次成功player/lastOutput，记录已尝试/失败并使票据非成功；不重试该输出。apply成功而Active转换失败：保存已经发生的输出/进度并Faulted，不能伪装零输出。最后输出成功而Completed转换失败：保留真实表Active，后续只重试终态转换、不重发最后输出。
- 原32项回执/表/队列容量不变；回执满时ingress保留控制命令，结果分别报告，不覆盖终态/不重放输出。排空队列和回执、全部票据终态后才允许既有session轮换。正常单轴数学Completed不是实测到位/机械停稳。

## 验证和证据
最终结果：纯core clean `-Wall -Wextra -Werror`八套通过（tick1384、容量719项断言）；Qt6.8.2主程序与独立工具完整clean链接；针对1/1、全套18/18、全套逐项重复5次共90次执行均在`QT_FATAL_WARNINGS=1`通过。旧主界面Charts仍有六处既有弃用编译警告，不称零编译警告。

最终结果见`pure-core-werror-final.log`、`build.log`、`targeted.log`、`ctest.log`、`repeat.log`。`source-before-build.sha256`/`source-consistency.log`校验正式构建与测试期间三份源码不变。`audit.py`/`audit.log`核对原0597 UI字节、404主程序/Backend/配置/worker不变、默认DisabledTransport、双真实策略关闭、生产依赖/include/nm隔离（具体模拟runtime不进入主程序）。相对404/原0597文件清单分别为`changed-since-404.txt`/`changed-since-0597.txt`。

回归包含逐拍梯形/S曲线、独立反馈/首样本/年龄边界/非法seq及时刻/回绕、迟到跳拍/倒退时钟、未知初态/转换/非有限参考、双轴零apply、apply后失败、Accepted/Active/Completed转换错误、取消/取消转换错误、32回执背压与终态不重放。保留初次失败日志：`pure-core-werror.log`（新切片严格Unconstrained守卫误拒舍入）、`pure-core-second-attempt.log`（仍被安全Limit守卫拒绝）；不是最终通过证据。首次针对命令错写选择器而匹配0测试，保留`targeted-empty-regex.log`；纠正为motion_virtual_cycle后实际1/1通过，见targeted.log，不把空运行当通过。后续成功尝试/最终guard前构建也保留，不混同最终源码。

复现：
```
make -C motion clean && make -C motion -j4 test
cmake -S . -B build-offline -DBUILD_TESTING=ON
cmake --build build-offline --clean-first -j4
QT_FATAL_WARNINGS=1 ctest --test-dir build-offline -R '^motion_virtual_cycle$' -V --output-on-failure
QT_FATAL_WARNINGS=1 ctest --test-dir build-offline -V --output-on-failure
QT_FATAL_WARNINGS=1 ctest --test-dir build-offline --repeat until-fail:5 --output-on-failure
```

## 未验证的物理项
未运行GUI、真实CLI、总线、用户机、部署或push。没有IgH/ecrt/PDO映射、真实WKC/链路/402状态机/使能握手、DC/实时周期同步、实测位置/速度/跟随误差/力限、真实停机或双轴同步。测试只验证虚拟时钟上的确定性软件事实；需另行授权、重新供电后完成I/O适配/现场标定与联锁验收，不能称真实周期执行或完整运动后端替换。
