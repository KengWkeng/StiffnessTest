#include "motion/axis.h"
#include "motion/planner.h"
#include "motion/runtime.h"
#include "test_support.h"

using namespace motion;

static PlanRequest baseReq(PlannerKind kind, double q0, double q1, double vmax, double amax, double jmax)
{
    PlanRequest r;
    r.kind = kind;
    r.start.q = Metres::from_m(q0);
    r.end.q = Metres::from_m(q1);
    r.limits.vmax = MetresPerSecond::from_m_s(vmax);
    r.limits.amax = MetresPerSecond2::from_m_s2(amax);
    r.limits.jmax = MetresPerSecond3::from_m_s3(jmax);
    r.limits.qMin = Metres::from_m(-10.0);
    r.limits.qMax = Metres::from_m(10.0);
    r.axis = AxisId{1};
    return r;
}

int main()
{
    // 梯形：1 m，vmax=1，amax=1 → 加速 1 s、无巡航、减速 1 s。
    PlanResult t = prepareTrajectory(baseReq(PlannerKind::Trapezoid, 0, 1, 1, 1, 0));
    expect_true(t.result.isOk() && t.segment.valid, "trapezoid 1m ok");
    expect_true(t.segment.skippedCruise, "trapezoid 1m no cruise");
    expect_near(t.segment.duration.seconds(), 2.0, 1e-6, "trapezoid 1m duration 2s");
    SampledPoint mid = sampleTrajectory(t.segment, DurationNs::from_ms(1000));
    expect_near(mid.q.v, 0.5, 1e-6, "trapezoid midpoint position 0.5 m");
    expect_near(mid.v.v, 1.0, 1e-6, "trapezoid midpoint velocity 1 m/s");
    SampledPoint end = sampleTrajectory(t.segment, t.segment.duration);
    expect_near(end.q.v, 1.0, 1e-6, "trapezoid ends at 1 m");
    expect_near(end.v.v, 0.0, 1e-6, "trapezoid ends at 0 vel");
    expect_true(end.ended, "trapezoid marked ended");

    // 更长行程带巡航：2 m，vmax=1，amax=1 → acc 1s / cruise 1s / dec 1s。
    PlanResult c = prepareTrajectory(baseReq(PlannerKind::Trapezoid, 0, 2, 1, 1, 0));
    expect_true(c.result.isOk() && !c.segment.skippedCruise, "trapezoid 2m has cruise");
    expect_near(c.segment.duration.seconds(), 3.0, 1e-6, "trapezoid 2m duration 3s");

    // 短行程三角：0.25 m，vmax=1，amax=1 → vp=0.5，duration=1 s。
    PlanResult s = prepareTrajectory(baseReq(PlannerKind::Trapezoid, 0, 0.25, 1, 1, 0));
    expect_true(s.result.isOk() && s.segment.skippedCruise, "short trapezoid no cruise");
    expect_near(s.segment.duration.seconds(), 1.0, 1e-6, "short trapezoid duration 1s");
    expect_near(sampleTrajectory(s.segment, DurationNs::from_ms(500)).v.v, 0.5, 1e-5, "short peak vel 0.5");

    // 反向
    PlanResult neg = prepareTrajectory(baseReq(PlannerKind::Trapezoid, 1, 0, 1, 1, 0));
    expect_true(neg.result.isOk(), "negative trapezoid ok");
    expect_near(sampleTrajectory(neg.segment, neg.segment.duration).q.v, 0.0, 1e-6, "negative ends at 0");

    // 零行程
    PlanResult z = prepareTrajectory(baseReq(PlannerKind::Trapezoid, 0, 0, 1, 1, 0));
    expect_true(z.result.isOk() && z.segment.duration.ns == 0, "zero move ok");

    // 不可行：行程不足以把 1 m/s 减到 0（需要 0.5 m）
    PlanRequest tooShort = baseReq(PlannerKind::Trapezoid, 0, 0.1, 1, 1, 0);
    tooShort.start.v = MetresPerSecond::from_m_s(1.0);
    tooShort.endVelocitySpecified = true;
    tooShort.end.v = MetresPerSecond::from_m_s(0.0);
    PlanResult inf = prepareTrajectory(tooShort);
    expect_true(!inf.result.isOk() && inf.result.status == Status::Infeasible,
                "too-short stop distance is infeasible, not relaxed");

    // 超 vmax 的起点速度不得被悄悄削掉
    PlanRequest overV = baseReq(PlannerKind::Trapezoid, 0, 1, 1, 1, 0);
    overV.start.v = MetresPerSecond::from_m_s(2.0);
    expect_true(prepareTrajectory(overV).result.status == Status::Infeasible, "v0>vmax infeasible");

    // 终点越限
    PlanRequest overQ = baseReq(PlannerKind::Trapezoid, 0, 20, 1, 1, 0);
    expect_true(prepareTrajectory(overQ).result.status == Status::Infeasible, "end outside limits");

    // 时间越界只钳位，不额外吸附
    SampledPoint after = sampleTrajectory(c.segment, DurationNs{c.segment.duration.ns + 1000000000});
    expect_true(after.clamped && after.ended, "sample after end is clamped");
    expect_near(after.q.v, 2.0, 1e-6, "clamped sample stays at planned end");

    // S 型 rest-to-rest：jmax=2，amax=1，vmax=1，D=2
    // Tj=amax/jmax=0.5，Ta=vmax/amax-Tj=0.5，v_acc=1
    // d_acc=0.5*1*(2*Tj+Ta)=0.75，Tv=(D-1.5)/1=0.5
    // T=4*Tj+2*Ta+Tv=3.5 s（七段：加加速、匀加速、减加速、巡航、对称减速）
    PlanResult sc = prepareTrajectory(baseReq(PlannerKind::SCurve, 0, 2, 1, 1, 2));
    expect_true(sc.result.isOk(), "s-curve 2m ok");
    expect_true(sc.segment.kind == PlannerKind::SCurve, "s-curve kind");
    expect_near(sc.segment.duration.seconds(), 3.5, 1e-4, "s-curve 2m duration 3.5s");
    expect_true(!sc.segment.skippedCruise && !sc.segment.skippedAccelHold, "s-curve has hold and cruise");
    SampledPoint scEnd = sampleTrajectory(sc.segment, sc.segment.duration);
    expect_near(scEnd.q.v, 2.0, 1e-4, "s-curve ends at 2 m");
    expect_near(scEnd.v.v, 0.0, 1e-4, "s-curve ends at 0 vel");
    expect_near(scEnd.a.v, 0.0, 1e-3, "s-curve ends at 0 acc");

    // 短 S 型应退化（跳过巡航甚至加速度平台），仍到终点且不放宽限值
    PlanResult scs = prepareTrajectory(baseReq(PlannerKind::SCurve, 0, 0.05, 1, 1, 2));
    expect_true(scs.result.isOk(), "short s-curve ok");
    expect_true(scs.segment.skippedCruise, "short s-curve skips cruise");
    expect_near(sampleTrajectory(scs.segment, scs.segment.duration).q.v, 0.05, 1e-4, "short s-curve end");
    expect_near(scs.segment.limitsUsed.vmax.v, 1.0, 0.0, "s-curve did not relax vmax");
    expect_near(scs.segment.limitsUsed.jmax.v, 2.0, 0.0, "s-curve did not relax jmax");

    // 非零边界的 S 型首版明确拒绝，不偷偷当梯形做
    PlanRequest scnz = baseReq(PlannerKind::SCurve, 0, 1, 1, 1, 2);
    scnz.start.v = MetresPerSecond::from_m_s(0.2);
    expect_true(prepareTrajectory(scnz).result.status == Status::Unsupported,
                "s-curve nonzero boundary unsupported, not silently planned");

    // 编码器计数序列：测试夹具 1 count = 100 nm（仅测试，不是硬件标定结论）
    DriveProfile prof{};
    prof.capabilities.csp = true;
    prof.capabilities.hasPositionActual = true;
    Kinematics kin{};
    kin.kind = KinematicKind::LinearScrew;
    kin.dimension = MotionDimension::Linear;
    kin.countsPerMetre = 1.0e7;  // 100 nm / count
    kin.direction = 1.0;
    SimulatedAxis axis(AxisId{1}, prof, kin);
    axis.setOperational(true);
    PlanResult tr = prepareTrajectory(baseReq(PlannerKind::Trapezoid, 0, 0.001, 0.01, 0.1, 0));
    expect_true(tr.result.isOk(), "1 mm trapezoid for count test");
    CycleContext ctx{};
    ctx.dt = DurationNs::from_ms(10);
    std::int32_t last = 0;
    bool first = true;
    bool jump = false;
    DurationNs tick{0};
    while (tick.ns <= tr.segment.duration.ns) {
        SampledPoint sp = sampleTrajectory(tr.segment, tick);
        ctx.nominal = TimeNs{tick.ns};
        expect_true(axis.applyPositionCommand(ctx, sp.q, sp.v, sp.a).isOk(), "apply cmd");
        const std::int32_t c = axis.lastCounts();
        if (!first && std::abs(static_cast<long>(c - last)) > 2000)
            jump = true;  // 单拍跳过过大（1 mm @ 10 ms / 0.01 m/s 量级应较小）
        last = c;
        first = false;
        tick.ns += 10 * 1000000;
    }
    expect_eq_i(axis.lastCounts(), 10000, "1 mm = 10000 counts at 100 nm/count fixture");
    expect_true(!jump, "count sequence has no huge single-step jump");

    return test_summary("test_planners");
}
