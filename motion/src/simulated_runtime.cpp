#include "motion/simulated_runtime.h"
#include <cmath>
#include <limits>

namespace motion {
namespace {
bool finite(double value) noexcept { return std::isfinite(value); }
bool validLimits(const TrajectoryLimits &l) noexcept
{
    return finite(l.qMin.v) && finite(l.qMax.v) && l.qMin.v < l.qMax.v &&
        finite(l.vmax.v) && l.vmax.v > 0 && finite(l.amax.v) && l.amax.v > 0 &&
        finite(l.jmax.v) && l.jmax.v >= 0;
}
}

SimulatedRuntime::SimulatedRuntime(DurationNs nominalCycle, DurationNs maxIntegrateDt) noexcept
    : m_clock(nominalCycle, maxIntegrateDt),
      m_clockValid(nominalCycle.ns > 0 && maxIntegrateDt.ns >= nominalCycle.ns)
{
}

void SimulatedRuntime::attachAxis(IAxis *axis) noexcept
{
    if (!axis) return;
    if (m_axisCount >= kMaxAxes) { m_axisOverflow = true; return; }
    m_axes[m_axisCount++] = axis;
}

Result SimulatedRuntime::setFeedbackMaxAge(DurationNs age) noexcept
{
    if (age.ns <= 0) return Result::err(Status::InvalidArgument, "explicit positive synthetic feedback max age required");
    if (m_bound) return Result::err(Status::Rejected, "cannot change feedback policy during bound program");
    m_feedbackMaxAge = age;
    return Result::ok();
}

Result SimulatedRuntime::submitPrepared(const CommandEnvelope &command, const InitialCommandState &initial) noexcept
{
    if (!m_svc || !m_player || m_player->isActive())
        return Result::err(Status::InvalidArgument, "service and inactive prepared player required");
    if (m_svc->pendingReceipts() || !m_svc->commands().empty())
        return Result::err(Status::QueueFull, "drain existing receipts/ingress before binding a new program");
    CommandState state;
    if (m_bound && ((!m_admissionConsumed) ||
        (m_svc->table().find(m_command.commandId, &state, nullptr) && !isTerminal(state))))
        return Result::err(Status::Rejected, "one synthetic program at a time");
    if (!command.commandId.value || !(command.sessionEpoch == m_svc->epoch()) ||
        !(command.configGeneration == m_svc->configGeneration()) ||
        command.protocolVersion != kCommandProtocolVersion ||
        command.expiresAtCycle.value <= command.validFromCycle.value ||
        command.expiresAtCycle.value <= m_clock.context().id.value)
        return Result::err(Status::InvalidArgument, "explicit current ticket/session/config/deadline required");
    if (command.type != CommandType::TrapezoidMove && command.type != CommandType::SCurveMove)
        return Result::err(Status::Unsupported, "synthetic slice supports prepared position moves only");
    if (m_svc->table().find(command.commandId, nullptr, nullptr))
        return Result::err(Status::Rejected, "ticket ID already present");
    const auto result = m_svc->makeClient().submit(command);
    if (!result.isOk()) return result;
    m_command = command; m_initial = initial;
    m_bound = true; m_admissionConsumed = false; m_started = false; m_finishPending = false;
    m_admissionResult = Result::ok();
    return Result::ok();
}

Result SimulatedRuntime::cancelPrepared() noexcept
{
    if (!m_svc || !m_bound) return Result::err(Status::NotActive, "no bound synthetic program");
    return m_svc->makeClient().cancel(m_command.commandId, CycleId{m_clock.context().id.value + 1});
}

bool SimulatedRuntime::takeReceipt(CommandReceipt *receipt) noexcept
{
    if (!m_svc || !m_svc->takeReceipt(receipt)) return false;
    // 本runtime只提交一个普通票据；后续同ID回执是取消，不覆盖第一次入表结果。
    if (m_bound && !m_admissionConsumed && receipt->commandId == m_command.commandId &&
        receipt->sessionEpoch == m_command.sessionEpoch) {
        m_admissionConsumed = true;
        m_admissionResult = receipt->result;
    }
    return true;
}

Result SimulatedRuntime::tryAdvanceAsyncSdo(DurationNs needed) noexcept
{
    if (needed.ns < 0) return Result::err(Status::InvalidArgument, "negative synthetic SDO budget");
    m_sdoNeeded = needed; m_sdoPending = true;
    const auto remain = m_clock.context().sdoBudgetRemaining;
    if (needed.ns > remain.ns && remain.ns != 0)
        return Result::err(Status::WouldBlockSend, "SDO deferred; will not crowd out unified send");
    return Result::ok();
}

Result SimulatedRuntime::checkInputs(const CycleContext &ctx, const AxisFeedback &fb) const noexcept
{
    if (m_axisCount != 1 || m_axisOverflow)
        return Result::err(Status::Unsupported, "entire multi-axis group rejected before apply; no synchronization in this slice");
    if (!m_clockValid || m_feedbackMaxAge.ns <= 0 || ctx.dt.ns <= 0)
        return Result::err(Status::InvalidArgument, "explicit clock and feedback age policy required");
    if (ctx.overdue || ctx.skippedCycles)
        return Result::err(Status::Timeout, "late/skipped synthetic tick; do not catch up trajectory time");
    if (!fb.positionValid || !fb.velocityValid || !fb.busValid || !fb.operational || !fb.enabled402 ||
        (fb.velocitySource != VelocitySource::DriveObject && fb.velocitySource != VelocitySource::PositionDifference) ||
        !(fb.axis == m_axes[0]->id()) || !finite(fb.q.v) || !finite(fb.v.v))
        return Result::err(Status::Rejected, "invalid synthetic position/velocity/bus/fake readiness");
    // 首样本允许时刻0，但seq必须非0；同一单调域中seq和时刻均严格递增。
    // 不推测回绕；回绕/倒退须新runtime/新会话显式重建来源基线。
    if (!fb.seq || fb.sampleTime.ns < 0 || fb.sampleTime.ns > ctx.observed.ns || fb.age.ns < 0 ||
        ctx.observed.ns - fb.sampleTime.ns > m_feedbackMaxAge.ns ||
        (m_haveSample && (fb.seq <= m_lastSampleSeq || fb.sampleTime.ns <= m_lastSampleTime.ns)))
        return Result::err(Status::Expired, "stale/repeated/regressed/wrapped synthetic feedback source");
    const auto &seg = m_player->segment();
    const auto &kin = m_axes[0]->kinematics();
    if (!seg.valid || !validLimits(seg.limitsUsed) ||
        !(seg.axis == fb.axis) || !(seg.configGeneration == m_command.configGeneration) ||
        (seg.kind != PlannerKind::Trapezoid && seg.kind != PlannerKind::SCurve) ||
        (seg.kind == PlannerKind::SCurve && seg.limitsUsed.jmax.v <= 0) ||
        (seg.kind == PlannerKind::SCurve) != (m_command.type == CommandType::SCurveMove) ||
        !requiredForMode(m_axes[0]->profile().capabilities, Cia402Mode::Csp) ||
        kin.dimension != MotionDimension::Linear || !finite(kin.countsPerMetre) || kin.countsPerMetre <= 0 ||
        !finite(kin.zeroOffset.v) || (kin.direction != 1 && kin.direction != -1))
        return Result::err(Status::InvalidArgument, "prepared limits/configuration/CSP capability/kinematics invalid");
    if (m_limits.count != 1 || !m_limits.axes[0].used || !(m_limits.axes[0].axis == seg.axis) ||
        m_limits.axes[0].qMin.v != seg.limitsUsed.qMin.v || m_limits.axes[0].qMax.v != seg.limitsUsed.qMax.v ||
        m_limits.axes[0].vmax.v != seg.limitsUsed.vmax.v || m_limits.axes[0].amax.v != seg.limitsUsed.amax.v)
        return Result::err(Status::InvalidArgument, "group limits must derive from the same prepared limits");
    if (!m_started && (m_initial.q.count != 1 || m_initial.v.count != 1 ||
        !m_initial.q.axisSlots[0].valid || !m_initial.v.axisSlots[0].valid ||
        !(m_initial.q.axisSlots[0].axis == seg.axis) || !(m_initial.v.axisSlots[0].axis == seg.axis) ||
        !(m_initial.command == m_command.commandId) || !finite(m_initial.a.v) ||
        m_initial.q.axisSlots[0].q.v != seg.start.q.v || m_initial.v.axisSlots[0].v.v != seg.start.v.v ||
        m_initial.a.v != seg.start.a.v || fb.q.v != seg.start.q.v || fb.v.v != seg.start.v.v))
        return Result::err(Status::InvalidArgument, "explicit matching synthetic initial q/v/a required; no cached zero");
    return Result::ok();
}

Result SimulatedRuntime::publish(Result result, const CycleContext &ctx) noexcept
{
    m_tick.result = result;
    if (m_svc) {
        m_tick.commandStateValid = m_bound && m_svc->table().find(m_command.commandId, &m_tick.commandState, nullptr);
        MotionSnapshot snap{};
        snap.cycle = ctx.id; snap.stamp = ctx.observed;
        snap.activeCommand = m_svc->table().active(); snap.activeState = m_svc->table().activeState();
        snap.qCmd = m_lastOut.q; snap.vCmd = m_lastOut.feedforwardVelocity;
        if (m_tick.feedbackAccepted) {
            snap.qAct.count = 1;
            snap.qAct.axisSlots[0] = AxisPositionSlot{m_tick.feedback.axis, m_tick.feedback.q, true};
        }
        // Snapshot.valid仅为复制通道有效，不是反馈有效性；synthetic源由本runtime装配保证。
        m_svc->snapshots().publish(snap);
    }
    return result;
}

Result SimulatedRuntime::fail(Result result, CycleId cycle) noexcept
{
    CommandState state;
    if (m_svc && m_bound && m_svc->table().find(m_command.commandId, &state, nullptr) && !isTerminal(state)) {
        const auto next = state == CommandState::Received ? CommandState::Rejected : CommandState::Faulted;
        const auto changed = m_svc->table().transition(m_command.commandId, next, cycle, result.status, result.reason);
        if (!changed.isOk()) result = changed;
    }
    m_lastSafety.verdict = SafetyVerdict::Hold;
    m_lastSafety.reason = result.reason;
    return result;
}

Result SimulatedRuntime::cycleOnce() noexcept
{
    m_tick = SimulatedTickReport{};
    m_lastSafety = SafetyDecision{}; m_lastSafety.verdict = SafetyVerdict::Hold;
    m_budget = CycleBudget{};
    if (!m_clockValid) return publish(Result::err(Status::InvalidArgument, "invalid synthetic clock"), m_clock.context());
    m_clock.advance(m_nextDelay); m_nextDelay = DurationNs{0};
    const auto ctx = m_clock.context();
    m_budget.cycle = m_clock.nominalCycle(); m_budget.wakeupJitter = ctx.jitterAbs;
    if (!m_svc) return publish(Result::err(Status::InvalidArgument, "exclusive synthetic service required"), ctx);
    m_tick.ingressResult = m_svc->ingestAtDeadline(ctx.id);
    if (!m_bound) return publish(m_tick.ingressResult, ctx);
    CommandState state;
    if (!m_svc->table().find(m_command.commandId, &state, nullptr)) {
        const auto result = m_admissionConsumed && !m_admissionResult.isOk() ? m_admissionResult :
            (m_tick.ingressResult.isOk() ? Result::err(Status::NotActive, "ticket not yet admitted") : m_tick.ingressResult);
        return publish(result, ctx);
    }
    if (isTerminal(state)) {
        const auto result = state == CommandState::Completed || state == CommandState::Cancelled ? Result::ok() :
            Result::err(ctx.id.value >= m_command.expiresAtCycle.value ? Status::Expired : Status::Rejected,
                        "synthetic ticket terminal; no output replay");
        return publish(result, ctx);
    }
    if (!(m_command.sessionEpoch == m_svc->epoch()) || !(m_command.configGeneration == m_svc->configGeneration()))
        return publish(fail(Result::err(Status::Rejected, "bound synthetic session/configuration changed"), ctx.id), ctx);
    if (state == CommandState::Stopping) {
        // 仅冻结参考，不发未知位置Hold、不自动宣称机构已停或票据已完成。
        m_tick.frozen = true;
        return publish(m_tick.ingressResult, ctx);
    }
    if (!m_tick.ingressResult.isOk()) {
        // 取消转换出错不能继续原目标；背压仅冻结，保留未消费的控制命令。
        m_tick.frozen = true;
        if (m_tick.ingressResult.status == Status::QueueFull) return publish(m_tick.ingressResult, ctx);
        return publish(fail(m_tick.ingressResult, ctx.id), ctx);
    }
    if (!m_admissionConsumed) return publish(Result::err(Status::NotActive, "drain admission receipt before execution"), ctx);
    if (!m_admissionResult.isOk()) return publish(fail(m_admissionResult, ctx.id), ctx);
    if (m_finishPending) {
        // 最后一拍已成功apply；终态转换失败仅重试状态，绝不重发最后目标。
        m_tick.referenceFinished = true;
        const auto result = m_svc->table().transition(m_command.commandId, CommandState::Completed, ctx.id,
            Status::Ok, "TEST_SYNTHETIC_TICK mathematical reference ended; not physical arrival");
        if (result.isOk()) m_finishPending = false;
        return publish(result, ctx);
    }
    if (!m_player || m_axisCount != 1 || m_axisOverflow)
        return publish(fail(Result::err(Status::Unsupported, "single-axis prepared synthetic assembly required; zero apply"), ctx.id), ctx);
    const auto fb = m_axes[0]->feedback();
    const auto checked = checkInputs(ctx, fb);
    if (!checked.isOk()) return publish(fail(checked, ctx.id), ctx);
    m_tick.feedback = fb; m_tick.feedback.age = ctx.observed - fb.sampleTime;
    m_tick.feedbackAccepted = true;
    if (m_svc->protective().isRaised() || m_svc->safety().protectiveStopLatched())
        return publish(fail(Result::err(Status::Faulted, "synthetic protective stop latched; no physical stop claim"), ctx.id), ctx);
    // 临时值试算；失败不得推进外部player或覆盖最后成功输出。
    TrajectoryPlayer trial = *m_player;
    if (!m_started) {
        const auto activated = trial.activate(m_initial);
        if (!activated.isOk()) return publish(fail(activated, ctx.id), ctx);
    }
    PositionReference ref{}; TrajectoryPlayerInput input{};
    const auto stepped = trial.step(ctx, input, ref);
    if (!stepped.isOk()) return publish(fail(stepped, ctx.id), ctx);
    if (ref.q.count != 1 || ref.feedforwardVelocity.count != 1 ||
        !ref.q.axisSlots[0].valid || !ref.feedforwardVelocity.axisSlots[0].valid ||
        !finite(ref.q.axisSlots[0].q.v) || !finite(ref.feedforwardVelocity.axisSlots[0].v.v))
        return publish(fail(Result::err(Status::Infeasible, "non-finite/invalid synthetic reference; zero apply"), ctx.id), ctx);
    ref.meta.expiresAtCycle = m_command.expiresAtCycle;
    if (!referenceValidAt(ref.meta, ctx.observed, ctx.id))
        return publish(fail(Result::err(Status::Expired, "synthetic reference expired"), ctx.id), ctx);
    GroupConstraintInput gin{};
    gin.requestedQ = ref.q; gin.requestedV = ref.feedforwardVelocity; gin.dt = ctx.dt;
    gin.currentQCmd = m_started ? m_lastOut.q : m_initial.q;
    gin.currentVCmd = m_started ? m_lastOut.feedforwardVelocity : m_initial.v;
    const auto constrained = constrainGroup(m_limits, gin);
    m_tick.constraintMethod = constrained.method;
    m_tick.constraintScale = constrained.commonScale;
    // 绝对坐标量化使差分误差约为ULP(q)/dt，不能用固定scale epsilon。
    // e_q + dt*e_v 是前一拍已观测的参考/输出偏差（非累计放大的许可量）；
    // 四个采样误差、四个重构ULP及gamma16局部算术构成位置量纲的包络。
    // 详见validation-round6推导。核心限值及实际constrained输出均不修改。
    const double dt = ctx.dt.seconds();
    const double eps = std::numeric_limits<double>::epsilon();
    const double gamma16 = (16 * eps) / (1 - 16 * eps);
    const double gamma32 = (32 * eps) / (1 - 32 * eps);
    const double q = ref.q.axisSlots[0].q.v;
    const double previousQ = gin.currentQCmd.axisSlots[0].q.v;
    const double previousV = gin.currentVCmd.axisSlots[0].v.v;
    const double previousRequested = m_started ? m_previousRequestedQ.v : m_initial.q.axisSlots[0].q.v;
    const double previousRequestedV = m_started ? m_previousRequestedStepV.v : m_initial.v.axisSlots[0].v.v;
    const double dq = q - previousQ;
    double coordinate = std::fmax(std::fabs(q), std::fabs(previousQ));
    coordinate = std::fmax(coordinate, std::fabs(previousRequested));
    const auto &segment = m_player->segment();
    if (!finite(segment.start.q.v) || !finite(segment.end.q.v))
        return publish(fail(Result::err(Status::Infeasible, "non-finite synthetic coordinate model"), ctx.id), ctx);
    coordinate = std::fmax(coordinate, std::fabs(segment.start.q.v));
    coordinate = std::fmax(coordinate, std::fabs(segment.end.q.v));
    const double duration = segment.duration.seconds();
    const double jerk = segment.kind == PlannerKind::SCurve ? segment.limitsUsed.jmax.v : 0;
    double displacementMagnitude = 0;
    for (std::uint8_t i = 0; i < segment.knotCount && i < kMaxTrajectoryKnots; ++i) {
        const auto &knot = segment.knots[i];
        if (!finite(knot.q.v) || !finite(knot.v.v) || !finite(knot.a.v) ||
            knot.t.ns < 0 || knot.t.ns > segment.duration.ns)
            return publish(fail(Result::err(Status::Infeasible, "non-finite synthetic coordinate model"), ctx.id), ctx);
        coordinate = std::fmax(coordinate, std::fabs(knot.q.v));
        const double magnitude = std::fabs(knot.v.v) * duration +
            0.5 * std::fabs(knot.a.v) * duration * duration + (jerk / 6) * duration * duration * duration;
        if (!finite(magnitude))
            return publish(fail(Result::err(Status::Infeasible, "non-finite synthetic sampling error bound"), ctx.id), ctx);
        const double outwardMagnitude = magnitude == 0 ? 0 : std::nextafter(
            magnitude / (1 - 16 * eps), std::numeric_limits<double>::infinity());
        displacementMagnitude = std::fmax(displacementMagnitude, outwardMagnitude);
    }
    // 三角不等式包围所有相位的位置。绝对q只参与最终一次加法的ULP；
    // 多项式算术误差按局部位移计，不把gamma32错误地乘在绝对坐标上。
    coordinate = std::nextafter(coordinate + displacementMagnitude, std::numeric_limits<double>::infinity());
    const double ulp = std::nextafter(coordinate, std::numeric_limits<double>::infinity()) - coordinate;
    const double velocityStep = segment.limitsUsed.vmax.v * dt;
    const double accelerationStep = segment.limitsUsed.amax.v * dt * dt;
    const double interval = std::fmin(velocityStep, accelerationStep); // m
    const double sampleError = ulp + gamma32 * displacementMagnitude;
    const double localError = 4 * sampleError + 4 * ulp + gamma16 * (std::fabs(dq) + std::fabs(previousV * dt) +
        velocityStep + accelerationStep);
    const double budget = std::fabs(previousRequested - previousQ) +
        dt * std::fabs(previousRequestedV - previousV) + localError;
    const double residual = constrained.q.count == 1 ? q - constrained.q.axisSlots[0].q.v :
        std::numeric_limits<double>::infinity();
    const double scaleResidual = std::fabs(dq) * std::fabs(1 - constrained.commonScale);
    m_tick.numericModelEvaluated = true;
    m_tick.coordinateUlp = Metres{ulp};
    m_tick.sampleRoundoffBound = Metres{sampleError};
    m_tick.numericPositionBudget = Metres{budget};
    m_tick.numericPositionResidual = Metres{residual};
    m_tick.numericScaleResidual = Metres{scaleResidual};
    m_tick.numericBudgetFraction = budget / interval;
    // 1e-15m是当前constrainGroup::consider的差分盲区，不是新物理限值。
    // 允许的整个数值包络严格小于可约束步幅的1/4096；不足就拒绝，不伪零误差。
    constexpr double maxBudgetFraction = 1.0 / 4096;
    if (!finite(dt) || dt <= 0 || !finite(velocityStep) || !finite(accelerationStep) ||
        !finite(duration) || duration < 0 || !finite(sampleError) || !finite(ulp) || !finite(budget) || !finite(m_tick.numericBudgetFraction) || interval <= 1e-15 ||
        budget > interval * maxBudgetFraction)
        return publish(fail(Result::err(Status::Infeasible, "synthetic numerical precision envelope insufficient/exhausted"), ctx.id), ctx);
    const bool withinBudget = finite(residual) && finite(scaleResidual) &&
        std::fabs(residual) <= budget && scaleResidual <= budget;
    const bool roundoffOnly = constrained.method == ExecutionMethod::Limited && withinBudget;
    if ((!withinBudget) || (constrained.method != ExecutionMethod::Unconstrained && !roundoffOnly) ||
        constrained.q.count != 1 || constrained.v.count != 1 ||
        !finite(constrained.q.axisSlots[0].q.v) || !finite(constrained.v.axisSlots[0].v.v) ||
        constrained.q.axisSlots[0].q.v < segment.limitsUsed.qMin.v ||
        constrained.q.axisSlots[0].q.v > segment.limitsUsed.qMax.v)
        return publish(fail(Result::err(Status::Infeasible, "constrained synthetic trial exceeds numeric envelope; progress frozen"), ctx.id), ctx);
    m_tick.numericEnvelopeAccepted = true;
    m_tick.numericLimitedAccepted = roundoffOnly;
    const double requestedStepV = (q - previousRequested) / dt;
    SafetyInput sin{}; sin.constrained = constrained;
    m_lastSafety = m_svc->safety().adjudicate(ctx, sin);
    if (m_lastSafety.verdict != SafetyVerdict::Allow &&
        !(roundoffOnly && m_lastSafety.verdict == SafetyVerdict::Limit))
        return publish(fail(Result::err(Status::Rejected, "synthetic safety refused output"), ctx.id), ctx);
    std::int32_t counts;
    if (!metresToCounts(m_axes[0]->kinematics(), constrained.q.axisSlots[0].q, &counts))
        return publish(fail(Result::err(Status::Infeasible, "synthetic target count overflow"), ctx.id), ctx);
    if (state == CommandState::Received) {
        const auto accepted = m_svc->table().transition(m_command.commandId, CommandState::Accepted, ctx.id,
            Status::Ok, "TEST_SYNTHETIC_TICK validated; no hardware permission");
        if (!accepted.isOk()) return publish(accepted, ctx);
    }
    m_tick.outputAttempted = true;
    const auto applied = m_axes[0]->applyPositionCommand(ctx, constrained.q.axisSlots[0].q,
        constrained.v.axisSlots[0].v, MetresPerSecond2{0});
    m_tick.outputResult = applied; m_lastOutputResult = applied;
    if (!applied.isOk()) return publish(fail(applied, ctx.id), ctx);
    PositionReference sent = ref; sent.q = constrained.q; sent.feedforwardVelocity = constrained.v;
    ConstraintReport report{}; report.requested = ref; report.constrained = sent;
    report.interval = ctx.dt; report.method = constrained.method; report.reasons = constrained.reasons;
    trial.onConstrained(report);
    *m_player = trial; m_lastOut = sent; m_started = true;
    m_tick.outputApplied = true;
    m_previousRequestedQ = Metres{q}; m_previousRequestedStepV = MetresPerSecond{requestedStepV};
    m_haveSample = true; m_lastSampleSeq = fb.seq; m_lastSampleTime = fb.sampleTime;
    if (state != CommandState::Active) {
        const auto active = m_svc->table().transition(m_command.commandId, CommandState::Active, ctx.id,
            Status::Ok, "TEST_SYNTHETIC_TICK apply succeeded; not drive acknowledgement");
        if (!active.isOk()) return publish(fail(active, ctx.id), ctx); // 不回退已成功apply的事实。
    }
    if (!trial.isActive()) {
        m_tick.referenceFinished = true; m_finishPending = true;
        const auto finished = m_svc->table().transition(m_command.commandId, CommandState::Completed, ctx.id,
            Status::Ok, "TEST_SYNTHETIC_TICK mathematical reference ended; not physical arrival");
        if (!finished.isOk()) return publish(finished, ctx);
        m_finishPending = false;
    }
    if (m_sdoPending && m_sdoNeeded.ns <= ctx.sdoBudgetRemaining.ns) m_sdoPending = false;
    return publish(Result::ok(), ctx);
}

}  // namespace motion
