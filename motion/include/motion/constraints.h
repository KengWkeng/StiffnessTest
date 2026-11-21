#ifndef MOTION_CONSTRAINTS_H
#define MOTION_CONSTRAINTS_H

// 轴组约束：求共同可行输出。一侧触限时不能另一侧继续原进度。
// 完成条件以约束后的执行状态为准，不能靠最后一拍强行吸附终点。

#include "motion/reference.h"
#include "motion/types.h"

#include <array>
#include <cstdint>

namespace motion {

struct AxisLimitSet {
    AxisId axis;
    Metres qMin;
    Metres qMax;
    MetresPerSecond vmax;
    MetresPerSecond2 amax;
    bool used = false;
};

struct GroupLimits {
    AxisGroupId group;
    std::array<AxisLimitSet, kMaxAxes> axes{};
    std::uint8_t count = 0;
};

struct GroupConstraintInput {
    AxisPositions requestedQ;
    AxisVelocities requestedV;
    AxisPositions currentQCmd;     // 上一拍约束后命令，用于限加速度
    AxisVelocities currentVCmd;
    DurationNs dt;
};

struct GroupConstraintOutput {
    AxisPositions q;
    AxisVelocities v;
    ConstraintFlag reasons = ConstraintFlag::None;
    ExecutionMethod method = ExecutionMethod::Unconstrained;
    double commonScale = 1.0;  // 共同缩放因子，1 表示未缩放
};

// 对请求位置做每轴行程/速度/加速度限制，并按共同缩放保持相对增量比例。
// 这是几何同步约束，不是力差恒零保证。
GroupConstraintOutput constrainGroup(const GroupLimits &limits,
                                     const GroupConstraintInput &in);

}  // namespace motion

#endif  // MOTION_CONSTRAINTS_H
