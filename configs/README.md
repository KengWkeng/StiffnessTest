# EtherCAT 台架设备配置（版本2）

本目录是设备清单与离线校验，不是 IgH 驱动，也不代表已建立周期采样。Qt“加载配置”可解析版本1/2；只读清单不创建串口设备，旧连接按钮与运动入口拒绝执行。不启动主站，不下载 PDO，不切状态，不清故障、不使能、不回零、不下发目标。

## 两份配置

- `ethercat-bench-readonly.json`：已纳入只读观测身份，保留两轴和两路力的扩展槽位。机械左右、AI物理接线和通道标定未确认，轴与力信号均禁用。
- `ethercat-bench-observed-readonly.json`：从 arm 的固定版本1现场配置副本添加版本2字段而来，源文件 SHA-256 为 `0e49a751bd2c361c74a1db2f00f7df3e89df63a6fb9124a34f56a006d6380c7a`。保留源文件的临时 force_left→channel0、force_right→channel1 与来源文字，但不将来源文字当作本代码取得的用户授权或实测接线；力信号仍 disabled、wiringVerified=false、无标定、无有效周期数据。迁移不覆盖源文件或用户本机配置。

## 当前观测与未配置项

历史只读记录保留在WIP提交 `6a23031` 的 `docs/ethercat-readonly-evidence.md`；本分支没有访问硬件。伺服为 position0/alias0，LC10E_V1.04；IO 为 position1/alias0，EC3A-CPU。两个0不冲突。第二伺服 `servo_future` 明确 enabled=false、expectedPresent=false、身份和位置未知，不虚构第二轴地址。伺服实际机械左右侧未知，所以 axis_left/right 的 deviceId 都为 null。

IO 的 `channelCandidates` 和现场元数据只记录对象描述：Val0..7为int16，VmACh0..7为float32，名称本身不能证明电压/电流单位。所有候选对象与有效力信号严格分开；模块禁止自动改写PDO。PREOP状态与SDO上传的0不能被标为有效周期反馈。

位置来自伺服编码器标准对象 `0x6064:00`。countsPerMm、inwardSign、originCounts、encoderCountsPerRev、gearRatio、travelMmPerRev 未确认则为 null。可在未来经标定直接提供 countsPerMm，或先核验机械参数后算出并核验该量；代码不凭默认减速比推算。applicationBindingVerified 与 conversionVerified 分别表示侧别绑定、应用毫米换算已核验，不代表实时样本有效。

## 原始量到电气量到力

版本2使用 `forceInputs[].calibration`：

1. rawToElectrical 显式给出 unit（V或mA）、scale、offset、rawMin、rawMax，计算 `electrical=raw*scale+offset`。
2. electricalToForce 显式给出 gainNPerUnit、zeroElectrical、electricalMin、electricalMax，计算 `force_N=(electrical-zeroElectrical)*gainNPerUnit`。
3. 未知字段保留 null，calibration.verified=false。verified=true 时缺任一参数、零增益、倒置范围均拒绝解析。版本2的旧 scaleNPerCount/offsetCounts 必须为 null，不允许与分段系数混用。AI接线、量程、单位与牛顿标定没有验证前不能输出有效力值。

非实时换算辅助函数在 HardwareCalibration.h 中；要求显式样本有效标记、已启用/已核验映射与接线/换算。超量程、NaN、过期样本（由运行时传入无效）、无标定时返回失败并清空输出为NaN，不复用上一次值。辅助函数不做PDO解码，也不自行访问主站。

## 在线状态与就绪条件

设备 enabled 是配置意图；observation/fieldObservation 是历史快照，二者都不是当前在线状态。HardwareRuntimeSnapshot 必须由未来真实运行时独立提供，不能从JSON历史观测构造。hardwareDeviceState 区分 Disabled、Missing、Unverified、Online；完整枚举前找不到设备只能视为Unverified。

HardwareReadiness 分别给出清单可读、双轴配置完整、双轴采集就绪与运动就绪，并列出原因：

- 两侧轴与力信号都存在、启用、身份与侧别/接线/映射/标定已核验。缺第二轴不得满足双轴配置条件。
- 实时运行时接入且枚举完整，设备身份匹配、在线、工作计数有效。
- 两侧编码器与两路力样本都有效、序号更新；接收时刻和当前时刻来自同一单调时钟，年龄不超显式 maximumAgeNs。没有新鲜度策略时不代填1ms或任何超时。
- 本版本 **motionReady 始终为 false**。即便示例测试构造了完整双轴采集条件，只读模式与尚未实现的真实运动运行时/机械限位互锁仍禁止运动。配置校验不是硬件STO，不能约束外部调试工具。

保留版本1导入，但不由版本1直接授予新版双轴采集就绪。默认串口禁用，不混装旧 motors/loadCell/displacementSensors 段；重复加载不累加设备。新增设备与信号可追加，ID/引用/alias+position/通道去重，PDO位宽必须匹配原始类型。

## 无硬件验证

```sh
cmake -S tests/config_inventory -B /tmp/stiffness-config-tests
cmake --build /tmp/stiffness-config-tests
ctest --test-dir /tmp/stiffness-config-tests --output-on-failure
```

需要Qt6 Core/SerialBus开发包。测试含结构校验、版本兼容、示例分段标定、缺轴/失联/无效WKC/超龄/重复序号阻断及空适配器下入口拒绝。所有测试中的标定系数与新增第二台伺服身份均为显式标注的合成示例，绝不写回现场配置。

本分支已迁移 axisSlots 宏兼容修复及 WIN32 app.rc 条件，并以 Qt6.8.2 完成主程序/附加工具链接。生产硬件策略和工具真实CLI入口均固定关闭，旧Modbus不会兜底。DataRecorder收尾已改为类型安全调用、工作线程析构，不强杀线程。完整回归见 `docs/validation/`；这不等于Qt6.5或实机验证。

## 新位移协议配置（单一旧设备管理链路）

`modbus-displacement-unconfigured.json` 沿用现有 `serialPort`、`modbus`、`displacementSensors` 三个段，不增加第二套适配器或配置来源。设备内 `schemaVersion=1` 描述本次新位移配置，**不是**顶层 EtherCAT 清单版本。协议固定 38400/8N1、03读0x0037两寄存器、ABCD有符号32位、每计数0.1um，输出mm；帧间隔至少30ms。

未知串口、站号、新鲜度阈值明确为null，设备disabled，不把手册示例1号站当作现场地址。`config.json`/`AllDevice.json` 的位移段已同样更新并禁用、去掉旧COM5；其他旧电机/力配置仅保留历史示例含义，不是新硬件的核验记录。不得直接依此启用硬件或自动清零。

现有 `ethercat_read_only` 清单仍禁止混装这些串口段；本补丁不绕过其保护。由统一集成者在本轮运行时配置入口决定新位移配置的接入，不能直接把示例拼入只读清单冒充已接通。精确接线片段和离线测试见 `tests/modbus_displacement/README.md`。
