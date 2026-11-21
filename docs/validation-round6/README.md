# 第六轮：绝对坐标平移下的数值误拒（基线9a5c548）

## 范围与先红后绿
仅改`motion/include/motion/simulated_runtime.h`、`motion/src/simulated_runtime.cpp`、`motion/tests/test_virtual_cycle.cpp`及本目录。没有改core协议/接口、规划器、组限幅器、worker、Backend/Runner、UI、配置源或真实策略。

独立扩展正式Rig，不运行或依赖`/tmp/q_scan`。运行旧runtime前只改测试，`red-tests.patch.gz`（gzip保留原始diff字节）记录该阶段diff；`red-runtime.sha256`由审计与git中9a5原字节核对。`red-core.log`及分开的`red-tick-stdout.log`/`red-tick-stderr.log`/`red-exit.log`确认8个平移起点失败，而q0=0通过：
- q0=±.002m：第2拍scale=0.99999999999996936；
- q0=±.01m：第3拍scale=0.99999999999994682；
- q0=±.1m：第5拍scale=0.99999999999977773；
- q0=1m第3拍、-1m第4拍失败。
所以审查给出的2mm/10mm数值被独立复现，未直接当事实采用。所有夹具保持vmax=.01m/s、amax=.1m/s²和1mm行程；平移的是全部位置量（初态/目标/位置边界/应用零点），没有放宽物理限值。

## 可审的有量纲误差包络
旧`scale >= 1-64ε`已删除。差分的误差依赖ULP(q)/dt，因而不能把固定scale epsilon简单调大。本段不假称绝对输出舍入已消失，也不另造规划器：仍使用原player采样和原constrainGroup的输出。

假设为当前binary浮点、正常舍入、由既有prepare得到的不可变片段；不把损坏片段/未知物理标定当已验证输入。ε使用double epsilon（比常用u=ε/2更保守），γn=nε/(1-nε)。下式单位除特别注明外均为m：
1. T为片段时长。对每个最多8个knot取局部位移幅度上界 `D=max(|v_k|T+|a_k|T²/2+|j|T³/6)`。梯形j=0，S型|j|用原限值。D计算按正项运算数用1/(1-16ε)放大并nextafter向外取整，不引入物理限值。未知/非有限knot或不合法时刻拒绝。
2. 位置量级由`max(|q_k|,|start/end|,|q_request|,|q_previous|)+D`三角包围，向外nextafter后取向上ULP，记U。采样只在最终一次`q_k+局部位移`加入绝对坐标，所以单样本包络`E_s=U+γ32 D`；γ32覆盖局部多项式/时间转换及正项包围计算的运算余量，不错误地把γ32乘绝对q。它是本slice的保守数值准入模型，不是规划器形式化验证或传感器精度证明。
3. 本拍局部差分/约束算术的包络 `E=4E_s+4U+γ16*(|dq|+|v_previous*dt|+vmax*dt+amax*dt²)`。四个采样误差覆盖当前/前两拍位置二阶差分的系数1、2、1；另留四个ULP给位置重构及差分链，γ16覆盖现有约束路径的局部乘除加减。这里没有以绝对坐标乘固定scale容差。
4. 只保存成功apply时的原始请求位置r及离散差分速度w（不是反馈，也不是分析速度）：`w=(r_n-r_(n-1))/dt`。初次用原显式初态q/v。下一拍预算 `B=|r_previous-q_previous_sent|+dt*|w_previous-v_previous_sent|+E`。前两项是已观测偏差，不是把上次许可预算累计成更大的许可；apply失败不会提交它们。
5. `H=min(vmax*dt,amax*dt²)`。**整个B必须≤H/4096**，否则明确Infeasible：`synthetic numerical precision envelope insufficient/exhausted`。这保留至少12bit局部步幅数值余量，是严格的软件精度门禁，不是扩宽物理限值。比较采用精确二进制缩放H*2^-12，不靠一次除法恰好舍入到上限。H≤1e-15m也拒绝：该常数对应现有`constraints.cpp::consider`的|dq|≤1e-15数值盲区，不是新的标定/现场阈值。非有限中间量、极小dt均不得降级为伪Hold。
6. 保留带符号位置残差 `R=q_request-q_constrained`，以及 `S=|dq|*|1-scale|`。两者都必须落在B内；不能因绝对输出舍入后R恰好为0就隐去仍非0的S。真正Held或可分辨的Limited超限拒绝。最终位置还须在原qMin/qMax内。

发送/lastOutput/轴命令仍原封不动使用核心constrained q/v，未用请求值替换、未拓宽限值、未改标Allow。报告保留真实constraintMethod/Scale及SafetyVerdict::Limit，新增U/E_s/B/R/S/预算比例、numericModelEvaluated、numericEnvelopeAccepted、numericLimitedAccepted；数值包络通过、apply成功、反馈有效是三个不同事实。未计算的默认0由evaluated=false区分，不伪装零误差。apply尝试失败、票据转换/回执/Stopping等已审语义不变。

不可辨认落在浮点包络内的“人为极微小超限”与同量级编码舍入的意图；本门禁从不因此跳过核心限幅，也不能提供实物安全/精确到位证明。要求更高精度时应拒绝或另审局部坐标/定点I/O实现，不能继续调大本轮上限。

## 平移/精度边界与负例
正式矩阵110格：起点0、±2mm、±10mm、±.1m、±1m、±100m，dt=1/2/5/10/20ms，正负1mm行程。每一成功拍检查原始参考/实际constrained/残差等式、预算上限、player只推进一次、独立反馈不回显、hardwareFeedbackValid=false及Limited不被改标。相对零原点的差异按报告B、向外ULP和编码行程量化误差比较，不调v/a或删边界断言。

**106格完成，4格明确数值预算耗尽，而不是宣称110格全部完成**：±100m、1ms、正负行程在第91拍累计的已观测差分偏差使B/H超过1/4096；前90拍成功，第91拍无apply、不推进、不覆盖旧输出并Faulted。其它原点/dt格完成，包括全部±2/±10mm、±.1/±1m。`matrix-first.log`保留最初把4个压力格也一律要求完成的失败；没有为通过而增大上限，最终将该压力格验收为可追溯的精度耗尽拒绝。此处不是说100m数值本身不可表示，而是当前绝对q/离散差分链不能再在既定包络内认证。此保守边界仍是限制。

±1e8/±1e12m在第一拍明确精度不足；1/10/100ns dt落入H数值盲区而零apply拒绝。非有限参考/knot/端点及比例未配置等负例保留。真实超限注入不改配置：a乘1.00001和1.00000001（0/±.01/±1m、dt5/10ms共20例）在第二拍可辨时均拒绝；位置/速度显著超限也零apply拒绝。旧apply失败、取消、容量、终态错误、独立源与双轴零apply测试全部仍跑。

## 证据、复现与不在范围内
最终实跑：纯core八套clean `-Wall -Wextra -Werror`通过（tick3187、容量719项断言）；Qt6.8.2的StiffnessTest与EthercatDiagnostics双target clean链接成功；fatalwarnings针对1/1、全量18/18及各项重复5次共90次执行通过。原Charts六处弃用编译警告仍在，不称零编译警告。`numeric-summary.json`从最终纯core日志抽取110格完整数值/结局，不混算精度拒绝为完成。

最终日志为`pure-core-werror.log`、`build.log`、`targeted.log`、`ctest.log`、`repeat.log`；中间尝试另名保留（其中matrix-second.log是Werror缩进编译失败，非最终结果）。`source-before-build.sha256`/`source-consistency.log`对应最终源码；`audit.py`/`audit.log`核对9a5范围、0597原UI字节、生产依赖/include/nm隔离、默认DisabledTransport及双真实策略关闭。文件清单见`changed-since-9a5.txt`和`changed-since-0597.txt`。

复现：`make -C motion clean && make -C motion -j4 test`；`cmake -S . -B build-offline -DBUILD_TESTING=ON && cmake --build build-offline --clean-first -j4`；`QT_FATAL_WARNINGS=1 ctest --test-dir build-offline -R '^motion_virtual_cycle$' -V --output-on-failure`；全量`-V --output-on-failure`；全量`--repeat until-fail:5 --output-on-failure`。

全程只在唯一modular树做离线编译/fake回归，未GUI、真实CLI、用户机/总线/硬件、部署或push。无新运行时接线、无真实IgH/PDO/WKC/402/DC同步或双轴执行；硬件反馈恒false。数学完成、模拟输出成功及本次数值修复都不是实测停止/到位或完整运动后端替换。
