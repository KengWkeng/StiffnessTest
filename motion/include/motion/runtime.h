#ifndef MOTION_RUNTIME_H
#define MOTION_RUNTIME_H

// EthercatRuntime 契约：唯一主站所有者。可写 PDO 指针不得交给算法或上位机。
// 本核心不链接 IgH；真实主站适配在后续切片实现。此处提供虚拟时钟与模拟运行时，
// 用于无硬件确定性测试。周期硬顺序：接收 → 输入有效性 → 参考步进 → 轴组约束
// → 安全裁决 → 统一发送。异步 SDO 只能使用发送前剩余余量，绝不能挤占发送。

#include "motion/axis.h"
#include "motion/cycle.h"
#include "motion/result.h"
#include "motion/safety.h"
#include "motion/types.h"

#include <cstdint>

namespace motion {

class VirtualClock {
public:
    explicit VirtualClock(DurationNs nominalCycle,
                          DurationNs maxIntegrateDt) noexcept;

    void advance(DurationNs actualWakeDelay) noexcept;  // 相对名义网格的偏差
    CycleContext context() const noexcept { return m_ctx; }
    DurationNs nominalCycle() const noexcept { return m_nominal; }
    void reset() noexcept;

private:
    DurationNs m_nominal;
    DurationNs m_maxIntegrateDt;
    CycleContext m_ctx{};
    TimeNs m_grid{};
};

struct CycleBudget {
    DurationNs receive;
    DurationNs input;
    DurationNs commands;
    DurationNs algorithm;
    DurationNs constraints;
    DurationNs send;
    DurationNs publish;
    DurationNs wakeupJitter;
    DurationNs margin;  // 待实测余量 M，此处只记录，不宣称已满足
    DurationNs cycle;
    bool sendCrowdedOut = false;  // 若为真，属于实现错误
};

class IEthercatRuntime {
public:
    virtual ~IEthercatRuntime() = default;

    // 周期线程入口。其他线程不得并行调用同一运行时。
    virtual Result cycleOnce() noexcept = 0;
    virtual CycleContext lastCycle() const noexcept = 0;
    virtual CycleBudget lastBudget() const noexcept = 0;
};

// 模拟运行时：按硬顺序走完一拍，不访问网卡或 IgH。
class SimulatedRuntime;  // 定义见 simulated_runtime.h，避免把测试装配泄漏到最小契约

}  // namespace motion

#endif  // MOTION_RUNTIME_H
