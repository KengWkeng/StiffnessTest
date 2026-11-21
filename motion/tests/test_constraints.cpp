#include "motion/constraints.h"
#include "test_support.h"

using namespace motion;

int main()
{
    GroupLimits lim{};
    lim.group = AxisGroupId{1};
    lim.count = 2;
    lim.axes[0] = AxisLimitSet{AxisId{1}, Metres::from_m(-1), Metres::from_m(1),
                               MetresPerSecond::from_m_s(1), MetresPerSecond2::from_m_s2(10), true};
    lim.axes[1] = AxisLimitSet{AxisId{2}, Metres::from_m(-1), Metres::from_m(1),
                               MetresPerSecond::from_m_s(1), MetresPerSecond2::from_m_s2(10), true};

    GroupConstraintInput in{};
    in.dt = DurationNs::from_ms(100);
    in.currentQCmd.count = 2;
    in.currentQCmd.axisSlots[0] = AxisPositionSlot{AxisId{1}, Metres::from_m(0.0), true};
    in.currentQCmd.axisSlots[1] = AxisPositionSlot{AxisId{2}, Metres::from_m(0.0), true};
    in.currentVCmd.count = 2;
    in.currentVCmd.axisSlots[0] = AxisVelocitySlot{AxisId{1}, MetresPerSecond{0}, true};
    in.currentVCmd.axisSlots[1] = AxisVelocitySlot{AxisId{2}, MetresPerSecond{0}, true};
    in.requestedQ.count = 2;
    in.requestedQ.axisSlots[0] = AxisPositionSlot{AxisId{1}, Metres::from_m(0.05), true};
    in.requestedQ.axisSlots[1] = AxisPositionSlot{AxisId{2}, Metres::from_m(0.05), true};

    GroupConstraintOutput ok = constrainGroup(lim, in);
    expect_near(ok.commonScale, 1.0, 1e-12, "unconstrained scale 1");
    expect_true(ok.method == ExecutionMethod::Unconstrained, "unconstrained method");

    // 轴 1 请求会越行程，共同缩放，轴 2 不能按原进度走
    in.currentQCmd.axisSlots[0].q = Metres::from_m(0.98);
    in.currentQCmd.axisSlots[1].q = Metres::from_m(0.50);
    in.requestedQ.axisSlots[0].q = Metres::from_m(1.10);  // +0.12，但只剩 0.02
    in.requestedQ.axisSlots[1].q = Metres::from_m(0.62);  // +0.12
    GroupConstraintOutput limd = constrainGroup(lim, in);
    expect_true(limd.commonScale < 1.0, "scale reduced");
    expect_true((limd.reasons & ConstraintFlag::GroupSyncScale) != ConstraintFlag::None, "group sync flag");
    expect_near(limd.q.axisSlots[0].q.v, 1.0, 1e-9, "axis 1 stopped at limit");
    const double dq1 = limd.q.axisSlots[0].q.v - 0.98;
    const double dq2 = limd.q.axisSlots[1].q.v - 0.50;
    expect_near(dq1, dq2, 1e-9, "both axes share the same scaled increment");
    expect_true(limd.q.axisSlots[1].q.v < 0.62 - 1e-9, "axis 2 did not keep original progress");

    in.dt = DurationNs{0};
    GroupConstraintOutput held = constrainGroup(lim, in);
    expect_true(held.method == ExecutionMethod::Held, "zero dt holds");

    return test_summary("test_constraints");
}
