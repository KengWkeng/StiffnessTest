#include "motion/simulated_runtime.h"

#include <cstddef>

namespace motion {

SimulatedRuntime::SimulatedRuntime(DurationNs nominalCycle, DurationNs maxIntegrateDt) noexcept
    : m_clock(nominalCycle, maxIntegrateDt)
{
}

void SimulatedRuntime::attachAxis(IAxis *axis) noexcept
{
    if (!axis || m_axisCount >= kMaxAxes)
        return;
    m_axes[m_axisCount++] = axis;
}

Result SimulatedRuntime::tryAdvanceAsyncSdo(DurationNs needed) noexcept
{
    m_sdoNeeded = needed;
    m_sdoPending = true;
    const DurationNs remain = m_clock.context().sdoBudgetRemaining;
    // 在 cycleOnce 里按发送前余量裁决；此处仅登记请求。
    if (needed.ns > remain.ns && remain.ns != 0)
        return Result::err(Status::WouldBlockSend, "SDO deferred; will not crowd out unified send");
    return Result::ok();
}

Result SimulatedRuntime::cycleOnce() noexcept
{
    m_clock.advance(m_nextDelay);
    m_nextDelay = DurationNs{0};
    const CycleContext ctx = m_clock.context();
    m_budget = CycleBudget{};
    m_budget.cycle = m_clock.nominalCycle();
    m_budget.wakeupJitter = ctx.jitterAbs;
    m_budget.sendCrowdedOut = false;

    // 1. 接收（模拟：无网卡）
    // 2. 输入有效性
    bool inputsFresh = true;
    bool busValid = true;
    for (std::uint8_t i = 0; i < m_axisCount; ++i) {
        const AxisFeedback fb = m_axes[i]->feedback();
        if (!fb.busValid)
            busValid = false;
        if (!fb.positionValid)
            inputsFresh = false;
    }

    // 3. 命令读取截止点
    if (m_svc)
        m_svc->ingestAtDeadline(ctx.id);

    // 4. 参考步进
    PositionReference ref{};
    bool haveRef = false;
    if (m_player && m_player->isActive()) {
        TrajectoryPlayerInput in{};
        const Result rs = m_player->step(ctx, in, ref);
        haveRef = rs.isOk();
    }

    // 5. 轴组约束
    GroupConstraintInput gin{};
    gin.requestedQ = ref.q;
    gin.requestedV = ref.feedforwardVelocity;
    gin.dt = ctx.dt;
    for (std::uint8_t i = 0; i < m_axisCount; ++i) {
        const AxisCommandState cs = m_axes[i]->commandState();
        if (cs.valid) {
            gin.currentQCmd.axisSlots[gin.currentQCmd.count++] =
                AxisPositionSlot{cs.axis, cs.qCmd, true};
            gin.currentVCmd.axisSlots[gin.currentVCmd.count++] =
                AxisVelocitySlot{cs.axis, cs.vCmd, true};
        }
    }
    GroupConstraintOutput constrained{};
    if (haveRef)
        constrained = constrainGroup(m_limits, gin);
    else {
        constrained.method = ExecutionMethod::Held;
        constrained.reasons = ConstraintFlag::InputInvalid;
        constrained.commonScale = 0.0;
    }

    ConstraintReport report{};
    report.requested = ref;
    report.constrained = ref;
    report.constrained.q = constrained.q;
    report.constrained.feedforwardVelocity = constrained.v;
    report.interval = ctx.dt;
    report.reasons = constrained.reasons;
    report.method = constrained.method;
    if (m_player)
        m_player->onConstrained(report);

    // 异步 SDO：只能用统一发送前的剩余余量。
    DurationNs sdoRemain = ctx.sdoBudgetRemaining;
    if (m_sdoPending) {
        if (m_sdoNeeded.ns <= sdoRemain.ns) {
            sdoRemain.ns -= m_sdoNeeded.ns;
            m_sdoPending = false;
        } else {
            // 推迟，绝不挤占发送。
            m_budget.margin = sdoRemain;
        }
    }

    // 6. 安全裁决
    SafetyInput sin{};
    sin.constrained = constrained;
    sin.busValid = busValid;
    sin.inputsFresh = inputsFresh;
    sin.commandValid = haveRef;
    sin.protectiveStopLatched = m_svc && m_svc->protective().isRaised();
    sin.heartbeatOk = true;
    if (m_svc)
        m_lastSafety = m_svc->safety().adjudicate(ctx, sin);
    else {
        SafetySupervisor tmp;
        m_lastSafety = tmp.adjudicate(ctx, sin);
    }

    // 7. 统一发送（模拟：把约束后位置交给轴；不得被 SDO 挤占）
    m_budget.send = DurationNs{1};
    if (m_lastSafety.verdict == SafetyVerdict::Allow
        || m_lastSafety.verdict == SafetyVerdict::Limit) {
        for (std::uint8_t i = 0; i < m_lastSafety.output.q.count && i < kMaxAxes; ++i) {
            const auto &slot = m_lastSafety.output.q.axisSlots[i];
            if (!slot.valid)
                continue;
            MetresPerSecond v{};
            for (std::uint8_t j = 0; j < m_lastSafety.output.v.count; ++j) {
                if (m_lastSafety.output.v.axisSlots[j].valid && m_lastSafety.output.v.axisSlots[j].axis == slot.axis)
                    v = m_lastSafety.output.v.axisSlots[j].v;
            }
            for (std::uint8_t a = 0; a < m_axisCount; ++a) {
                if (m_axes[a]->id() == slot.axis)
                    m_axes[a]->applyPositionCommand(ctx, slot.q, v, MetresPerSecond2{0});
            }
        }
    }
    m_lastOut = report.constrained;

    // 8. 发布快照
    if (m_svc) {
        MotionSnapshot snap{};
        snap.cycle = ctx.id;
        snap.stamp = ctx.nominal;
        snap.activeCommand = m_svc->table().active();
        snap.activeState = m_svc->table().activeState();
        snap.qCmd = m_lastSafety.output.q;
        snap.valid = true;
        m_svc->snapshots().publish(snap);
    }
    m_budget.sendCrowdedOut = false;
    return Result::ok();
}

}  // namespace motion
