#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

// 有限行程规划器：非实时 prepare，产出只读、预分配、不可变的轨迹片段。
// 梯形允许加速度阶跃，不得宣称具备有限 jerk。
// S 型采用分段恒定 jerk（加速度分段线性的七段或退化剖面），必须在请求中给出 jerk 上限。
// 无法满足约束时返回 Infeasible，不得偷偷放宽 vmax/amax/jmax。

#include "motion/reference.h"
#include "motion/result.h"
#include "motion/types.h"

#include <array>
#include <cstdint>

namespace motion {

enum class PlannerKind : std::uint8_t {
    Trapezoid = 0,
    SCurve = 1
};

struct BoundaryState {
    Metres q;
    MetresPerSecond v;
    MetresPerSecond2 a;
};

struct TrajectoryLimits {
    MetresPerSecond vmax;
    MetresPerSecond2 amax;
    MetresPerSecond3 jmax;  // 仅 S 型使用；梯形必须忽略且不得据此宣称限 jerk
    Metres qMin;
    Metres qMax;
};

struct PlanRequest {
    PlannerKind kind = PlannerKind::Trapezoid;
    BoundaryState start;
    BoundaryState end;          // 目标位置；未声明的终点速度/加速度应为 0，除非显式给出
    bool endVelocitySpecified = false;
    TrajectoryLimits limits;
    ConfigGeneration configGeneration;
    AxisGroupId axisGroup;
    AxisId axis;                // 首版单轴规划；轴组同步由协调器缩放，不在规划器内暗改另一轴
};

enum class SegmentPhase : std::uint8_t {
    AccelJerk = 0,     // S: +j
    AccelHold,         // S: +a 或梯形加速
    AccelJerkDown,     // S: -j 进入巡航
    Cruise,
    DecelJerk,         // S: -j
    DecelHold,         // S: -a 或梯形减速
    DecelJerkUp,       // S: +j 收尾
    Idle
};

struct TrajectoryKnot {
    DurationNs t;  // 相对片段起点
    Metres q;
    MetresPerSecond v;
    MetresPerSecond2 a;
    MetresPerSecond3 j;
    SegmentPhase phase = SegmentPhase::Idle;
};

inline constexpr std::size_t kMaxTrajectoryKnots = 8;  // 七段 S 型 + 终点

struct TrajectorySegment {
    bool valid = false;
    PlannerKind kind = PlannerKind::Trapezoid;
    ConfigGeneration configGeneration;
    AxisGroupId axisGroup;
    AxisId axis;
    DurationNs duration;
    BoundaryState start;
    BoundaryState end;
    TrajectoryLimits limitsUsed;  // 必须等于请求限值，不得被规划器改宽松
    std::array<TrajectoryKnot, kMaxTrajectoryKnots> knots{};
    std::uint8_t knotCount = 0;
    bool skippedCruise = false;
    bool skippedAccelHold = false;
    bool skippedDecelHold = false;
};

struct PlanResult {
    Result result = Result::ok();
    TrajectorySegment segment;
};

// 非实时准备。不得操作轴或 PDO。
PlanResult prepareTrajectory(const PlanRequest &request);

// 按时间采样只读片段。t 超出 [0, duration] 时钳在终点并置 clamped。
// 不在此处做终点吸附到编码器计数；计数量化在映射层 / 模拟轴进行。
struct SampledPoint {
    Metres q;
    MetresPerSecond v;
    MetresPerSecond2 a;
    MetresPerSecond3 j;
    SegmentPhase phase = SegmentPhase::Idle;
    bool clamped = false;  // 时间越界被钳位，不是“强行吸附终点”
    bool ended = false;
};

SampledPoint sampleTrajectory(const TrajectorySegment &seg, DurationNs t);

}  // namespace motion

#endif  // MOTION_PLANNER_H
