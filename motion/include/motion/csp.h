#ifndef MOTION_CSP_H
#define MOTION_CSP_H

// CSP 位置参考播放器与速度代理。
// 全程模式 8。速度意图由约束后速度积分到连续位置状态，不得每拍用实测位置加 v×dt。
// 一条位置轨迹只由一个有状态路径负责时间推进。

#include "motion/axis.h"
#include "motion/planner.h"
#include "motion/reference.h"
#include "motion/reference_source.h"
#include "motion/result.h"

namespace motion {

struct TrajectoryPlayerInput {
    // 播放器不依赖外部观测来推进命令状态；反馈仅用于监督，不重置积分器。
    bool reserved = false;
};

class TrajectoryPlayer final
    : public IRealtimeReferenceSource<TrajectoryPlayerInput, PositionReference, ConstraintReport> {
public:
    Result load(const TrajectorySegment &segment) noexcept;

    Result activate(const InitialCommandState &initial) noexcept override;
    Result step(const CycleContext &cycle, const TrajectoryPlayerInput &in,
                PositionReference &out) noexcept override;
    void onConstrained(const ConstraintReport &report) noexcept override;
    void requestStop(StopPolicy policy) noexcept override;
    void reset(const ResetContext &ctx) noexcept override;
    bool isActive() const noexcept override { return m_active; }

    DurationNs elapsed() const noexcept { return m_elapsed; }
    const TrajectorySegment &segment() const noexcept { return m_seg; }
    AxisCommandState lastConstrained() const noexcept { return m_last; }
    bool stopRequested() const noexcept { return m_stop; }

private:
    TrajectorySegment m_seg{};
    bool m_loaded = false;
    bool m_active = false;
    bool m_stop = false;
    StopPolicy m_stopPolicy = StopPolicy::ControlledDecel;
    DurationNs m_elapsed{};
    TimeNs m_startTime{};
    AxisId m_axis{};
    CommandId m_command{};
    Generation m_generation{};
    AxisCommandState m_last{};
    ConstraintReport m_lastReport{};
};

struct VelocityProxyInput {
    VelocityIntent intent;
    bool intentValid = false;
};

// 把有声明时间区间的速度意图转为 CSP 位置参考。不是 CSV。
class CspVelocityProxy final
    : public IRealtimeReferenceSource<VelocityProxyInput, PositionReference, ConstraintReport> {
public:
    Result configure(AxisId axis, TrajectoryLimits limits) noexcept;

    Result activate(const InitialCommandState &initial) noexcept override;
    Result step(const CycleContext &cycle, const VelocityProxyInput &in,
                PositionReference &out) noexcept override;
    void onConstrained(const ConstraintReport &report) noexcept override;
    void requestStop(StopPolicy policy) noexcept override;
    void reset(const ResetContext &ctx) noexcept override;
    bool isActive() const noexcept override { return m_active; }

    Metres qCmd() const noexcept { return m_q; }
    MetresPerSecond vCmd() const noexcept { return m_v; }

private:
    AxisId m_axis{};
    TrajectoryLimits m_limits{};
    bool m_configured = false;
    bool m_active = false;
    bool m_stop = false;
    Metres m_q{};
    MetresPerSecond m_v{};
    MetresPerSecond2 m_a{};
    CommandId m_command{};
    Generation m_generation{};
};

}  // namespace motion

#endif  // MOTION_CSP_H
