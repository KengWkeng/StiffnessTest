#ifndef MOTION_REFERENCE_SOURCE_H
#define MOTION_REFERENCE_SOURCE_H

// 实时参考源契约。每轴或轴组同一时刻只有一个有效参考源租约。
// reset 只允许在非活动状态；停止不受策略自身许可限制。
// 周期内禁止堆分配、阻塞、异常传播或无界遍历。

#include "motion/reference.h"
#include "motion/result.h"
#include "motion/types.h"

namespace motion {

struct InitialCommandState {
    AxisPositions q;
    AxisVelocities v;
    MetresPerSecond2 a;  // 标量占位：首版单轴/对称加载用共同加速度命令状态
    CommandId command;
    Generation generation;
    LeaseId lease;
};

struct ResetContext {
    AxisPositions qCmd;  // 约束后命令位置，不得用实测位置直接覆盖以掩盖跟随误差
    AxisVelocities vCmd;
    const char *reason = nullptr;
};

template <class Input, class Output, class Report>
class IRealtimeReferenceSource {
public:
    virtual ~IRealtimeReferenceSource() = default;

    virtual Result activate(const InitialCommandState &initial) noexcept = 0;
    virtual Result step(const CycleContext &cycle, const Input &in, Output &out) noexcept = 0;
    virtual void onConstrained(const Report &report) noexcept = 0;
    virtual void requestStop(StopPolicy policy) noexcept = 0;
    virtual void reset(const ResetContext &ctx) noexcept = 0;
    virtual bool isActive() const noexcept = 0;
};

}  // namespace motion

#endif  // MOTION_REFERENCE_SOURCE_H
