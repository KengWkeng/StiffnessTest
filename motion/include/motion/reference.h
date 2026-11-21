#ifndef MOTION_REFERENCE_H
#define MOTION_REFERENCE_H

#include "motion/cycle.h"
#include "motion/types.h"

#include <array>
#include <cstdint>

namespace motion {

struct ReferenceMeta {
    CommandId command;
    Generation generation;
    TimeNs validFrom;
    TimeNs validUntil;  // validUntil < validFrom 视为无效；到期后不得沿用为新目标
    CycleId validFromCycle;
    CycleId expiresAtCycle;
};

inline bool referenceValidAt(const ReferenceMeta &meta, TimeNs now, CycleId cycle)
{
    if (meta.validUntil.ns != 0 && now.ns >= meta.validUntil.ns)
        return false;
    if (meta.expiresAtCycle.value != 0 && !(cycle < meta.expiresAtCycle))
        return false;
    if (cycle.value != 0 && cycle < meta.validFromCycle)
        return false;
    if (meta.validFrom.ns != 0 && now < meta.validFrom)
        return false;
    return true;
}

// 固定容量轴组位置/速度。未使用的槽位 valid=false。
struct AxisPositionSlot {
    AxisId axis;
    Metres q;
    bool valid = false;
};

struct AxisVelocitySlot {
    AxisId axis;
    MetresPerSecond v;
    bool valid = false;
};

struct AxisPositions {
    std::array<AxisPositionSlot, kMaxAxes> axisSlots{};
    std::uint8_t count = 0;
};

struct AxisVelocities {
    std::array<AxisVelocitySlot, kMaxAxes> axisSlots{};
    std::uint8_t count = 0;
};

struct PositionReference {
    AxisPositions q;
    // 可选、已声明语义的前馈；未声明时 valid=false，不得假定驱动支持。
    AxisVelocities feedforwardVelocity;
    ReferenceMeta meta;
};

// CSP 下的速度意图（速度代理），不是 CSV 模式。
struct VelocityIntent {
    AxisVelocities v;
    ReferenceMeta meta;
};

enum class ConstraintFlag : std::uint32_t {
    None = 0,
    VelocityLimit = 1u << 0,
    AccelerationLimit = 1u << 1,
    JerkLimit = 1u << 2,
    PositionLimit = 1u << 3,
    GroupSyncScale = 1u << 4,
    SafetyOverride = 1u << 5,
    FollowingError = 1u << 6,
    InputInvalid = 1u << 7
};

inline ConstraintFlag operator|(ConstraintFlag a, ConstraintFlag b)
{
    return static_cast<ConstraintFlag>(static_cast<std::uint32_t>(a) | static_cast<std::uint32_t>(b));
}
inline ConstraintFlag operator&(ConstraintFlag a, ConstraintFlag b)
{
    return static_cast<ConstraintFlag>(static_cast<std::uint32_t>(a) & static_cast<std::uint32_t>(b));
}

enum class ExecutionMethod : std::uint8_t {
    Unconstrained = 0,
    Limited = 1,
    Stopped = 2,
    Held = 3
};

// onConstrained 回传：提交成功不等于驱动已接收或机构已执行。
struct ConstraintReport {
    PositionReference requested;
    PositionReference constrained;
    DurationNs interval;
    ConstraintFlag reasons = ConstraintFlag::None;
    ExecutionMethod method = ExecutionMethod::Unconstrained;
};

}  // namespace motion

#endif  // MOTION_REFERENCE_H
