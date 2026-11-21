#ifndef MOTION_CYCLE_H
#define MOTION_CYCLE_H

// 周期上下文。名义网格、实际唤醒与实际 dt 分开记录。
// 迟到后不得用一个巨大 dt 积分越过限值；超期/跳周期按策略冻结或故障，不无界追赶。

#include "motion/types.h"

namespace motion {

struct CycleContext {
    CycleId id;
    TimeNs nominal;   // 本拍名义网格时刻（运行时钟域）
    TimeNs observed;  // 实际唤醒/开始处理时刻
    DurationNs dt;    // 用于本拍积分的受限 dt，不得直接等于无界迟到量
    DurationNs wakeupJitter;  // observed - nominal，可正可负（以绝对值记录在 jitterAbs）
    DurationNs jitterAbs;
    bool overdue = false;     // 相对名义网格迟到
    std::uint32_t skippedCycles = 0;
    // 本拍用于异步 SDO 的剩余余量（统一发送之前）。余量不足必须推迟。
    DurationNs sdoBudgetRemaining;
};

// 由虚拟或真实运行时根据唤醒偏差计算本拍积分 dt：超过 maxIntegrateDt 则截断并置 overdue。
inline DurationNs clampIntegrateDt(DurationNs rawDt, DurationNs maxIntegrateDt, bool *clipped)
{
    if (rawDt.ns < 0)
        rawDt.ns = 0;
    if (rawDt.ns > maxIntegrateDt.ns) {
        if (clipped)
            *clipped = true;
        return maxIntegrateDt;
    }
    if (clipped)
        *clipped = false;
    return rawDt;
}

}  // namespace motion

#endif  // MOTION_CYCLE_H
