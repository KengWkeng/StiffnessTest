#include "motion/stiffness_adapt.h"
#include "test_support.h"

using namespace motion;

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

int main()
{
    expect_near(meanFeed(Metres::from_m(0.4), Metres::from_m(0.2)).v, 0.3, 1e-12, "s = (qL+qR)/2");
    expect_near(differential(Metres::from_m(0.4), Metres::from_m(0.2)).v, 0.1, 1e-12, "b = (qL-qR)/2");
    expect_near(leftFromSb(Metres::from_m(0.3), Metres::from_m(0.1)).v, 0.4, 1e-12, "qL = s+b");
    expect_near(rightFromSb(Metres::from_m(0.3), Metres::from_m(0.1)).v, 0.2, 1e-12, "qR = s-b");

    StiffnessFacade fac;
    StiffnessFacadeRequest req{};
    req.left = AxisId{1};
    req.right = AxisId{2};
    req.criteria = BalanceCriteria{};  // incomplete
    expect_true(fac.startBalance(req, CommandId{1}).status == Status::InvalidArgument,
                "refuses to invent missing thresholds");

    req.criteria = completeCriteria();
    req.loadingIncrementProvided = true;
    req.loadingIncrement = Metres::from_mm(1.0);
    expect_true(fac.startBalance(req, CommandId{1}).isOk(), "startBalance with complete criteria");
    expect_true(fac.status().phase == StiffnessPhase::ContactSeek, "starts in contact seek");

    expect_true(fac.startSynchronousLoading(CommandId{2}).status == Status::Rejected,
                "cannot enter B before qualification");

    BalanceQuality zero{};
    zero.leftForceValid = true;
    zero.rightForceValid = true;
    zero.pairable = true;
    zero.contactEstablished = false;  // 零力
    zero.forceDifferenceOk = true;    // 零力差也会是真，但不能合格
    zero.velocitySettled = true;
    zero.windowSatisfied = true;
    zero.protectiveClear = true;
    zero.qualified = true;  // 调用方若误设，门面必须拒绝
    expect_true(fac.updateQuality(zero).isOk(), "note zero-force quality");
    expect_true(!fac.status().quality.qualified, "zero force is not balance");
    expect_true(fac.status().phase != StiffnessPhase::BalanceQualified, "not qualified");

    BalanceQuality ok = zero;
    ok.contactEstablished = true;
    ok.qualified = true;
    expect_true(fac.updateQuality(ok).isOk(), "qualified quality");
    expect_true(fac.status().quality.qualified, "qualified accepted");
    expect_true(fac.status().phase == StiffnessPhase::BalanceQualified, "phase becomes qualified");

    expect_true(fac.startSynchronousLoading(CommandId{2}).isOk(), "B starts from qualified");
    expect_true(fac.status().phase == StiffnessPhase::SynchronousLoading, "in phase B");

    BalanceQuality drop = ok;
    drop.forceDifferenceOk = false;
    drop.qualified = false;
    expect_true(fac.updateQuality(drop).isOk(), "quality drop in B");
    expect_true(fac.status().phase == StiffnessPhase::SynchronousLoading,
                "quality drop does not silently return to A");

    expect_true(fac.requestStop(StopPolicy::ControlledDecel).isOk(), "stop");
    expect_true(fac.status().phase == StiffnessPhase::Stopping, "stopping");

    return test_summary("test_stiffness_facade");
}
