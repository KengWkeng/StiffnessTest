#include <cmath>
#include "motion/simulated_runtime.h"
#include "test_support.h"

using namespace motion;

static DriveProfile testProfile()
{
    DriveProfile p{};
    p.capabilities.csp = true;
    p.capabilities.hasPositionActual = true;
    return p;
}

static Kinematics testKin()
{
    Kinematics k{};
    k.dimension = MotionDimension::Linear;
    k.countsPerMetre = 1.0e7;
    k.direction = 1.0;
    return k;
}

int main()
{
    const DurationNs cycle = DurationNs::from_ms(10);
    const DurationNs maxDt = DurationNs::from_ms(20);
    VirtualClock clock(cycle, maxDt);
    clock.advance(DurationNs{0});
    expect_eq_i(clock.context().id.value, 1, "first cycle id 1");
    expect_eq_i(clock.context().dt.ns, cycle.ns, "nominal dt");
    expect_true(!clock.context().overdue, "not overdue");

    clock.advance(DurationNs::from_ms(50));  // 迟到 50 ms，积分 dt 上限 20 ms
    expect_true(clock.context().overdue, "late wake marked overdue");
    expect_eq_i(clock.context().dt.ns, maxDt.ns, "integrate dt clipped; no huge dt");
    expect_true(clock.context().skippedCycles >= 1, "skipped cycles recorded");

    SimulatedRuntime rt(cycle, maxDt);
    MotionService svc;
    SimulatedAxis axis(AxisId{1}, testProfile(), testKin());
    axis.setOperational(true);
    // 先给一个初始命令状态，便于后续差分
    CycleContext warm = clock.context();
    axis.applyPositionCommand(warm, Metres{0}, MetresPerSecond{0}, MetresPerSecond2{0});

    rt.attachService(&svc);
    rt.attachAxis(&axis);

    PlanRequest req;
    req.kind = PlannerKind::Trapezoid;
    req.start.q = Metres::from_m(0);
    req.end.q = Metres::from_m(0.001);
    req.limits.vmax = MetresPerSecond::from_m_s(0.01);
    req.limits.amax = MetresPerSecond2::from_m_s2(0.1);
    req.limits.qMin = Metres::from_m(-1);
    req.limits.qMax = Metres::from_m(1);
    req.axis = AxisId{1};
    PlanResult plan = prepareTrajectory(req);
    expect_true(plan.result.isOk(), "plan for runtime");
    TrajectoryPlayer player;
    player.load(plan.segment);
    InitialCommandState init{};
    init.q.count = 1;
    init.q.axisSlots[0] = AxisPositionSlot{AxisId{1}, Metres{0}, true};
    init.command = CommandId{8};
    player.activate(init);
    rt.attachPlayer(&player);

    GroupLimits lim{};
    lim.count = 1;
    lim.axes[0] = AxisLimitSet{AxisId{1}, Metres::from_m(-1), Metres::from_m(1),
                               MetresPerSecond::from_m_s(1), MetresPerSecond2::from_m_s2(1), true};
    rt.setGroupLimits(lim);

    expect_true(rt.cycleOnce().isOk(), "cycle 1");
    expect_true(!rt.lastBudget().sendCrowdedOut, "send not crowded out");

    // 过大 SDO 不得挤占发送
    const Result sdo = rt.tryAdvanceAsyncSdo(DurationNs::from_ms(1000));
    // 登记后在下一拍按余量推迟
    rt.setNextWakeDelay(DurationNs{0});
    expect_true(rt.cycleOnce().isOk(), "cycle with deferred SDO");
    expect_true(!rt.lastBudget().sendCrowdedOut, "deferred SDO must not crowd out send");
    (void)sdo;

    // 超期积分：50 ms 迟到仍用 20 ms dt
    const Metres qBefore = axis.feedback().q;
    rt.setNextWakeDelay(DurationNs::from_ms(50));
    expect_true(rt.cycleOnce().isOk(), "late cycle");
    expect_eq_i(rt.lastCycle().dt.ns, maxDt.ns, "runtime uses clipped dt");
    const double dq = std::fabs(axis.feedback().q.v - qBefore.v);
    expect_true(dq < 0.01 * 0.03, "late cycle did not integrate with 50 ms of unclipped velocity");

    return test_summary("test_virtual_cycle");
}
