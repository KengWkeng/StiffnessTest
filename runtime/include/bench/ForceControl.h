#pragma once
#include "motion/axis.h"
#include "motion/reference_source.h"
#include "motion/stiffness_adapt.h"
#include <array>

namespace bench {
// 力控只定义契约，未选择算法、增益或阈值。所有对象由RT独占，准备在非RT。
struct CalibratedForce {
    motion::ForceSample sample;
    std::uint64_t calibrationGeneration = 0;
    bool calibrated = false, sourceTimeKnown = false, sourceAgeKnown = false;
};
enum class LoadingGoalKind : std::uint8_t {
    None,
    ForceNewtons,
    FeedMetres,
    FeedRateMetresPerSecond
};
struct LoadingGoal {
    LoadingGoalKind kind = LoadingGoalKind::None;
    double value = 0;
    motion::ReferenceMeta meta;
    motion::BalanceCriteria criteria;
    std::uint64_t parameterGeneration = 0;
    bool provided = false;
};
struct ForceBalanceInput {
    LoadingGoal goal;
    std::array<CalibratedForce, 2> forces{};
    std::array<motion::AxisFeedback, 2> feedback{};
    std::array<motion::AxisCommandState, 2> command{};
    motion::DurationNs pairSkew;
    motion::StiffnessPhase phase = motion::StiffnessPhase::Idle;
    bool pairable = false;
};
struct AppliedReferenceReport {
    motion::ConstraintReport constraints;
    bool submitted = false; // 不是硬件接收或实测到位
};
using IForceBalanceLaw = motion::IRealtimeReferenceSource<ForceBalanceInput, motion::VelocityIntent,
                                                          AppliedReferenceReport>;
// 未实现力控时必须显式拒绝，不能用双零输入/空输出假装闭环。
class UnavailableForceLaw final : public IForceBalanceLaw {
  public:
    motion::Result activate(const motion::InitialCommandState &) noexcept override;
    motion::Result step(const motion::CycleContext &, const ForceBalanceInput &,
                        motion::VelocityIntent &) noexcept override;
    void onConstrained(const AppliedReferenceReport &) noexcept override {}
    void requestStop(motion::StopPolicy) noexcept override {}
    void reset(const motion::ResetContext &) noexcept override {}
    bool isActive() const noexcept override {
        return false;
    }
};
} // namespace bench
