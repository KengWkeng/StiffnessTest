# 原版Qt6基线上的离线模块化集成

第二轮收敛：已有业务move/sync入口通过显式模拟适配器接入配置规划和纯bridge票据；无真实运动或反馈。新增证据见`validation-round2/`。

## 基线与保留

唯一实现目录 `/workspace/StiffnessTest-qt6-modular`，分支 `ethercat-qt6-modular`，基线 `0597f052eb03112e708da3da4867e0617b3d9423`。旧树及WIP `6a23031`保留，不reset、删除旧树或修改用户机。主窗口 `.ui`、`.h`、`main.cpp`与基线字节相同。只改主窗口已有加载/连接处理函数，不更改布局/样式、不搬调试dock、手输规划预览和额外CSP控件。

## 目标边界

- `motion_core`：原先已测纯C++17核心，axisSlots修复；没有Qt、IgH或设备实现依赖。含明确命名的模拟运行时，生产应用不实例化它。
- `hardware_configuration`：仅QtCore的共享JSON校验/换算/就绪模型，无tools反向包含。
- `configured_motion`：共享配置 → PlanRequest → prepareTrajectory；核心唯一负责梯形/S曲线。统一单位转SI，机械边界独立于动态目标，未知比例/符号/原点/算法/限值拒绝；历史快照不能授予实时有效。
- `ExperimentRunner::prepareConfiguredMove(axisIndex,startMm,targetMm)`：业务毫米坐标的薄接线，业务目标仍由原命令来源提供，无新增目标输入。此辅助函数只准备轨迹；既有业务move/sync入口经OfflineMotionBackend复用同一规划器，模拟模式另行显式选择，不授予运动许可。
- `stiffness_motion_bridge`：复用纯C++业务桥，由offline_motion链接并用于模拟票据提交/取消，同时单独回归；没有把旧额外阶段A/B界面或CSP路径搬回生产主窗。
- `StiffnessTest`：链接offline_motion→configured_motion/stiffness_motion_bridge→motion_core，不链接任何Session/CliTransport或tools头；保留原业务外观，硬件连接/实验/运动及零点写入均拒绝，不回退旧串口。
- `EthercatDiagnostics`：独立UI → Controller → worker，CSV和事件文件后台写入；配置文档只依赖共享模型。独立日志查看器不控制落盘。

## 规划和有效性

每轴 `planning` 明确 `kind`、`coordinateUnit`、`vmax`、`amax`、`jmax`、`positionMin/Max`、`limitsVerified`。S曲线为静止到静止，jmax必需；梯形不强造jerk。位置mm及速度/加速度/jerk相应/s幂转换成SI；encoder_count使用已核验countsPerMm、方向和原点。配置缺项明确失败，不使用主窗旧速度输入或硬编码机械常数补齐。

两路原始SDO的成功只表示软件读取和前后身份核验通过，不是周期PDO、有效N或新鲜源样本；源时间/年龄未知。CSV保留接收UTC/单调时钟、序号、对象/类型、原始值、成功/错误、事务年龄、未标定和cyclicFeedbackValid=false；模拟另附TEST_SIMULATION来源列。无标定不生成牛顿值。

## 尚未完成的真实生产执行

这是离线编译/模拟回归交付，不是完整运动替换验收或实机可测试交付。`ExperimentRunner::moveMotor/syncMoveToPosition`默认拒绝真实操作；显式选择ExplicitSimulation并提供配置绑定的一次性合成起点后，走配置规划→纯bridge/MotionClient模拟票据→显式数学完成或取消。起点不从旧缓存读取，数学终点也不回填缓存或触发targetReached/自动实验。

具体缺项：真实IgH主站/周期PDO运行时、有效0x6064编码器反馈及同源时间戳、双轴在线/WKC与机械联锁、实际控制字/CSP执行、使能与撤销状态机、生产业务命令到该运行时的完整适配。没有这些不能把旧`m_lastMotorPositions`默认0当有效编码器起点，也不能安全地用旧Modbus调用作为后端替换。下一阶段需要补齐并审查后端，不是修改配置或翻开一个运行时开关就宣称完成。

两轴侧别/第二伺服身份、计数比例/原点/方向、力标定与有效刷新条件仍未知。历史PREOP下全零原因未解，不做本轮硬件读取或SAFEOP试探。硬件断电是预期离线，模拟通过不能证明传感器已通。

## 证据

`docs/validation/`保留b8基线证据，`docs/validation-round2/`提供本轮完整构建/回归输出、环境和UI哈希及目标依赖/文件清单。Qt6.8.2链接兼容项目最低6.5要求，不等于在Qt6.5运行过；保留的Charts弃用警告来自原版API。没有运行GUI、用户机程序或真实CLI，没有推送、部署或写总线。
