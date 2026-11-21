#include "motion/csp.h"
#include "test_support.h"

using namespace motion;

int main()
{
    CspVelocityProxy proxy;
    TrajectoryLimits lim{};
    lim.vmax = MetresPerSecond::from_m_s(1.0);
    lim.amax = MetresPerSecond2::from_m_s2(1.0);
    lim.qMin = Metres::from_m(-1.0);
    lim.qMax = Metres::from_m(1.0);
    expect_true(proxy.configure(AxisId{1}, lim).isOk(), "configure proxy");

    InitialCommandState init{};
    init.q.count = 1;
    init.q.axisSlots[0] = AxisPositionSlot{AxisId{1}, Metres::from_m(0.0), true};
    init.v.count = 1;
    init.v.axisSlots[0] = AxisVelocitySlot{AxisId{1}, MetresPerSecond::from_m_s(0.0), true};
    init.command = CommandId{7};
    expect_true(proxy.activate(init).isOk(), "activate from command state");

    CycleContext ctx{};
    ctx.id = CycleId{1};
    ctx.dt = DurationNs::from_ms(100);  // 0.1 s
    ctx.observed = TimeNs{100000000};

    VelocityProxyInput in{};
    in.intentValid = true;
    in.intent.v.count = 1;
    in.intent.v.axisSlots[0] = AxisVelocitySlot{AxisId{1}, MetresPerSecond::from_m_s(1.0), true};
    in.intent.meta.validUntil = TimeNs{10 * 1000000000LL};
    in.intent.meta.expiresAtCycle = CycleId{1000};

    PositionReference out{};
    expect_true(proxy.step(ctx, in, out).isOk(), "step 1");
    // amax=1, dt=0.1 → v 只能到 0.1，q=0.01
    expect_near(proxy.vCmd().v, 0.1, 1e-12, "accel limited to 0.1 m/s");
    expect_near(proxy.qCmd().v, 0.01, 1e-12, "position integrated from command vel");

    // 假装实测位置在 0，若错误地用实测+q 积分会跳回 0 附近
    ctx.id = CycleId{2};
    ctx.observed.ns += 100000000;
    expect_true(proxy.step(ctx, in, out).isOk(), "step 2");
    expect_near(proxy.vCmd().v, 0.2, 1e-12, "second step vel 0.2");
    expect_near(proxy.qCmd().v, 0.03, 1e-12, "integrates command state, not measured q");

    // 过期意图不得沿用旧速度
    in.intent.meta.expiresAtCycle = CycleId{2};  // valid if cycle < 2, so cycle 2 is expired
    ctx.id = CycleId{2};
    CspVelocityProxy p2;
    p2.configure(AxisId{1}, lim);
    p2.activate(init);
    ctx.id = CycleId{1};
    in.intent.meta.expiresAtCycle = CycleId{2};
    p2.step(ctx, in, out);
    ctx.id = CycleId{2};
    ctx.dt = DurationNs::from_ms(100);
    expect_true(p2.step(ctx, in, out).isOk(), "expired intent step");
    expect_true(p2.vCmd().v < 0.1 + 1e-12, "expired intent does not keep accelerating as old target");

    // onConstrained 用约束后命令更新
    ConstraintReport r{};
    r.constrained.q.count = 1;
    r.constrained.q.axisSlots[0] = AxisPositionSlot{AxisId{1}, Metres::from_m(0.5), true};
    r.constrained.feedforwardVelocity.count = 1;
    r.constrained.feedforwardVelocity.axisSlots[0] = AxisVelocitySlot{AxisId{1}, MetresPerSecond{0}, true};
    proxy.onConstrained(r);
    expect_near(proxy.qCmd().v, 0.5, 1e-12, "onConstrained updates command integrator");

    // 轨迹播放器
    PlanRequest req;
    req.kind = PlannerKind::Trapezoid;
    req.start.q = Metres::from_m(0);
    req.end.q = Metres::from_m(1);
    req.limits.vmax = MetresPerSecond::from_m_s(1);
    req.limits.amax = MetresPerSecond2::from_m_s2(1);
    req.limits.qMin = Metres::from_m(-10);
    req.limits.qMax = Metres::from_m(10);
    req.axis = AxisId{1};
    PlanResult plan = prepareTrajectory(req);
    TrajectoryPlayer player;
    expect_true(player.load(plan.segment).isOk(), "load segment");
    expect_true(player.activate(init).isOk(), "activate player");
    TrajectoryPlayerInput pin{};
    PositionReference pref{};
    CycleContext c2{};
    c2.dt = DurationNs::from_ms(100);
    int steps = 0;
    while (player.isActive() && steps < 100) {
        c2.id = CycleId{static_cast<std::uint64_t>(steps + 1)};
        expect_true(player.step(c2, pin, pref).isOk(), "player step");
        ++steps;
    }
    expect_true(!player.isActive(), "player finishes");
    expect_near(pref.q.axisSlots[0].q.v, 1.0, 2e-3, "player ends near 1 m");

    return test_summary("test_csp_proxy");
}
