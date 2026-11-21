#include "StiffnessMotionBridge.h"
#include "test_support.h"

using namespace motion;
using namespace stiffness;

static BalanceCriteria completeCriteria()
{
    BalanceCriteria c;
    c.contactThresholdProvided = true;
    c.contactThreshold = Newtons::from_n(5.0);
    c.forceDifferenceProvided = true;
    c.forceDifferenceMax = Newtons::from_n(1.0);
    c.velocitySettleProvided = true;
    c.velocitySettleMax = MetresPerSecond::from_mm_s(0.1);
    c.windowProvided = true;
    c.stableWindow = DurationNs::from_ms(200);
    c.sensorTimeoutProvided = true;
    c.sensorTimeout = DurationNs::from_ms(100);
    return c;
}

static StiffnessFacadeRequest completeRequest()
{
    StiffnessFacadeRequest req{};
    req.left = AxisId{1};
    req.right = AxisId{2};
    req.criteria = completeCriteria();
    req.loadingIncrementProvided = true;
    req.loadingIncrement = Metres::from_mm(1.0);
    return req;
}

static void feedForces(StiffnessMotionBridge &b, double fL, double fR, std::uint64_t seq, TimeNs now)
{
    b.noteForce(0, fL, now.ns / 1000000, seq, now);
    b.noteForce(1, fR, now.ns / 1000000, seq, now);
}

int main()
{
    StiffnessMotionBridge bridge;
    StiffnessFacadeRequest incomplete{};
    incomplete.left = AxisId{1};
    incomplete.right = AxisId{2};
    expect_true(bridge.startBalance(incomplete).status == Status::InvalidArgument,
                "refuses to invent missing thresholds");

    StiffnessFacadeRequest req = completeRequest();
    expect_true(bridge.startBalance(req).isOk(), "startBalance with complete criteria");
    expect_true(bridge.facadeStatus().phase == StiffnessPhase::ContactSeek, "starts in contact seek");

    bridge.ingestSubmitted(CycleId{1});
    CommandState st{};
    expect_true(bridge.service().table().find(bridge.lastCommandId(), &st, nullptr)
                    && st == CommandState::Received,
                "StartBalance ingested via MotionClient");

    expect_true(bridge.startSynchronousLoading().status == Status::Rejected,
                "cannot enter B before qualification");

    // 坐标：s=(qL+qR)/2，总闭合 2s；b 保留。
    bridge.setApplicationPositions(Metres::from_m(0.4), Metres::from_m(0.2), true);
    expect_near(bridge.coordinates().s.v, 0.3, 1e-12, "s = (qL+qR)/2");
    expect_near(bridge.coordinates().b.v, 0.1, 1e-12, "b = (qL-qR)/2");
    expect_near(2.0 * bridge.coordinates().s.v, 0.6, 1e-12, "jaw closure is 2s");
    expect_true(bridge.coordinates().fromApplicationAxes, "s,b from application axes, not raw sensors");

    TimeNs t = TimeNs::from_ns(1 * 1000000LL);
    feedForces(bridge, 0.0, 0.0, 1, t);
    MetresPerSecond z = MetresPerSecond::from_m_s(0.0);
    expect_true(bridge.refreshQuality(t, z, z, true, true).isOk(), "zero-force quality update");
    expect_true(!bridge.facadeStatus().quality.qualified, "zero force is not balance");
    expect_true(bridge.facadeStatus().phase != StiffnessPhase::BalanceQualified, "not qualified");

    // 窗口 200 ms：接触后不足窗口仍不合格。
    t = TimeNs::from_ns(10 * 1000000LL);
    feedForces(bridge, 6.0, 5.5, 2, t);
    expect_true(bridge.refreshQuality(t, z, z, true, true).isOk(), "contact but window incomplete");
    expect_true(!bridge.facadeStatus().quality.windowSatisfied, "window not yet satisfied");
    expect_true(!bridge.facadeStatus().quality.qualified, "not qualified before window");

    t = TimeNs::from_ns(220 * 1000000LL);
    feedForces(bridge, 6.0, 5.5, 3, t);
    expect_true(bridge.refreshQuality(t, z, z, true, true).isOk(), "window elapsed");
    expect_true(bridge.facadeStatus().quality.qualified, "qualified after window");
    expect_true(bridge.facadeStatus().phase == StiffnessPhase::BalanceQualified, "phase becomes qualified");

    expect_true(bridge.startSynchronousLoading().isOk(), "B starts only after qualified");
    expect_true(bridge.facadeStatus().phase == StiffnessPhase::SynchronousLoading, "in phase B");
    const Metres bAtSwitch = bridge.coordinates().b;
    expect_near(bAtSwitch.v, 0.1, 1e-12, "phase B keeps the balance offset");

    // 阶段 B 力差越限：应软件停止并锁存，不回 A。
    t = TimeNs::from_ns(230 * 1000000LL);
    feedForces(bridge, 8.0, 5.5, 4, t);
    expect_true(bridge.refreshQuality(t, z, z, true, true).isOk(), "quality drop in B triggers software stop");
    expect_true(bridge.phaseBImbalanceLatched(), "imbalance latched");
    expect_true(bridge.facadeStatus().phase == StiffnessPhase::Stopping,
                "quality drop in B does not silently return to A");

    // 位移样本：重复序号是 HeldRepeat；差分速度需要同源有效间隔。
    StiffnessMotionBridge vel;
    TimeNs t0 = TimeNs::from_ns(1000 * 1000000LL);
    TimeNs t1 = TimeNs::from_ns(2000 * 1000000LL);
    vel.noteDisplacement(0, 0.0, 1000, 10, true, t0);
    vel.noteDisplacement(0, 1.0, 2000, 11, true, t1);
    DisplacementSample prev{}, cur = vel.sensors().disp[0];
    expect_true(vel.takePrevDisplacement(0, &prev), "previous sample kept");
    MetresPerSecond v{};
    expect_true(StiffnessMotionBridge::differenceVelocity(prev, cur, &v), "velocity from homologous samples");
    expect_near(v.mm_s(), 1.0, 1e-9, "1 mm over 1 s is 1 mm/s");

    vel.noteDisplacement(0, 1.0, 2000, 11, true, TimeNs::from_ns(2500 * 1000000LL));
    expect_true(vel.sensors().disp[0].quality == SampleQuality::HeldRepeat,
                "repeated seq is HeldRepeat, not a new measurement");

    DisplacementSample bad = cur;
    bad.valid = false;
    expect_true(!StiffnessMotionBridge::differenceVelocity(prev, bad, &v), "invalid sample has no velocity");

    // 超时力不能维持合格。
    StiffnessMotionBridge timeoutBridge;
    expect_true(timeoutBridge.startBalance(req).isOk(), "timeout case start");
    TimeNs tStart = TimeNs::from_ns(0);
    feedForces(timeoutBridge, 6.0, 5.5, 1, tStart);
    expect_true(timeoutBridge.refreshQuality(TimeNs::from_ns(200 * 1000000LL), z, z, true, true).isOk(),
                "refresh after sensor timeout");
    expect_true(!timeoutBridge.facadeStatus().quality.leftForceValid, "timed-out force is not valid");
    expect_true(!timeoutBridge.facadeStatus().quality.qualified, "timeout prevents qualification");

    // 未提供速度则不能合格。
    StiffnessMotionBridge noVel;
    expect_true(noVel.startBalance(req).isOk(), "no-velocity start");
    TimeNs tn = TimeNs::from_ns(0);
    feedForces(noVel, 6.0, 5.5, 1, tn);
    expect_true(noVel.refreshQuality(TimeNs::from_ns(300 * 1000000LL), z, z, false, true).isOk(),
                "refresh without measured velocity");
    expect_true(!noVel.facadeStatus().quality.velocitySettled, "missing velocity is not settled");
    expect_true(!noVel.facadeStatus().quality.qualified, "do not invent velocity to qualify");

    return test_summary("test_stiffness_motion_bridge");
}
