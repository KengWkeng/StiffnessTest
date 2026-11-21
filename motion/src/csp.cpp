#include "motion/csp.h"

#include <cmath>

namespace motion {

Result TrajectoryPlayer::load(const TrajectorySegment &segment) noexcept
{
    if (!segment.valid || segment.knotCount == 0)
        return Result::err(Status::InvalidArgument, "invalid trajectory segment");
    if (m_active)
        return Result::err(Status::NotActive, "cannot load while player is active; stop and reset first");
    m_seg = segment;
    m_loaded = true;
    m_elapsed = DurationNs{0};
    return Result::ok();
}

Result TrajectoryPlayer::activate(const InitialCommandState &initial) noexcept
{
    if (!m_loaded)
        return Result::err(Status::NotActive, "no trajectory loaded");
    m_active = true;
    m_stop = false;
    m_elapsed = DurationNs{0};
    m_startTime = TimeNs{0};
    m_axis = m_seg.axis;
    m_command = initial.command;
    m_generation = initial.generation;
    m_last.axis = m_axis;
    m_last.qCmd = m_seg.start.q;
    m_last.vCmd = m_seg.start.v;
    m_last.aCmd = m_seg.start.a;
    m_last.valid = true;
    return Result::ok();
}

Result TrajectoryPlayer::step(const CycleContext &cycle, const TrajectoryPlayerInput &,
                              PositionReference &out) noexcept
{
    out = PositionReference{};
    if (!m_active)
        return Result::err(Status::NotActive, "player not active");

    if (m_stop) {
        // 停止请求：不再推进轨迹时间；保持最后约束后命令，由上层按 StopPolicy 处理。
        out.q.count = 1;
        out.q.axisSlots[0] = AxisPositionSlot{m_axis, m_last.qCmd, true};
        out.feedforwardVelocity.count = 1;
        out.feedforwardVelocity.axisSlots[0] = AxisVelocitySlot{m_axis, MetresPerSecond{0}, true};
        out.meta.command = m_command;
        out.meta.generation = m_generation;
        return Result::ok();
    }

    m_elapsed = DurationNs{m_elapsed.ns + cycle.dt.ns};
    const SampledPoint s = sampleTrajectory(m_seg, m_elapsed);
    out.q.count = 1;
    out.q.axisSlots[0] = AxisPositionSlot{m_axis, s.q, true};
    out.feedforwardVelocity.count = 1;
    out.feedforwardVelocity.axisSlots[0] = AxisVelocitySlot{m_axis, s.v, true};
    out.meta.command = m_command;
    out.meta.generation = m_generation;
    out.meta.validFromCycle = cycle.id;
    m_last.axis = m_axis;
    m_last.qCmd = s.q;
    m_last.vCmd = s.v;
    m_last.aCmd = s.a;
    m_last.valid = true;
    if (s.ended)
        m_active = false;
    return Result::ok();
}

void TrajectoryPlayer::onConstrained(const ConstraintReport &report) noexcept
{
    m_lastReport = report;
    if (report.constrained.q.count > 0 && report.constrained.q.axisSlots[0].valid) {
        m_last.qCmd = report.constrained.q.axisSlots[0].q;
        m_last.valid = true;
    }
    if (report.constrained.feedforwardVelocity.count > 0
        && report.constrained.feedforwardVelocity.axisSlots[0].valid)
        m_last.vCmd = report.constrained.feedforwardVelocity.axisSlots[0].v;
}

void TrajectoryPlayer::requestStop(StopPolicy policy) noexcept
{
    m_stop = true;
    m_stopPolicy = policy;
}

void TrajectoryPlayer::reset(const ResetContext &ctx) noexcept
{
    if (m_active)
        m_active = false;  // 调用方应先 requestStop；此处允许测试中的强制复位
    m_stop = false;
    m_elapsed = DurationNs{0};
    if (ctx.qCmd.count > 0 && ctx.qCmd.axisSlots[0].valid)
        m_last.qCmd = ctx.qCmd.axisSlots[0].q;
    if (ctx.vCmd.count > 0 && ctx.vCmd.axisSlots[0].valid)
        m_last.vCmd = ctx.vCmd.axisSlots[0].v;
}

Result CspVelocityProxy::configure(AxisId axis, TrajectoryLimits limits) noexcept
{
    if (!(limits.vmax.v > 0.0) || !(limits.amax.v > 0.0))
        return Result::err(Status::InvalidArgument, "velocity proxy requires vmax>0 and amax>0");
    if (m_active)
        return Result::err(Status::NotActive, "cannot reconfigure while active");
    m_axis = axis;
    m_limits = limits;
    m_configured = true;
    return Result::ok();
}

Result CspVelocityProxy::activate(const InitialCommandState &initial) noexcept
{
    if (!m_configured)
        return Result::err(Status::NotActive, "proxy not configured");
    Metres q = initial.q.count > 0 ? initial.q.axisSlots[0].q : Metres{0};
    MetresPerSecond v = initial.v.count > 0 ? initial.v.axisSlots[0].v : MetresPerSecond{0};
    m_q = q;
    m_v = v;
    m_a = initial.a;
    m_command = initial.command;
    m_generation = initial.generation;
    m_active = true;
    m_stop = false;
    return Result::ok();
}

Result CspVelocityProxy::step(const CycleContext &cycle, const VelocityProxyInput &in,
                              PositionReference &out) noexcept
{
    out = PositionReference{};
    if (!m_active)
        return Result::err(Status::NotActive, "proxy not active");
    const double dt = cycle.dt.seconds();
    if (dt <= 0.0)
        return Result::err(Status::InvalidArgument, "non-positive dt");

    double vReq = 0.0;
    if (!m_stop && in.intentValid) {
        if (!referenceValidAt(in.intent.meta, cycle.observed, cycle.id)) {
            // 超期意图不得沿用为新目标；按 0 速度受控停，而不是保持旧速度无限积分。
            vReq = 0.0;
        } else if (in.intent.v.count > 0 && in.intent.v.axisSlots[0].valid)
            vReq = in.intent.v.axisSlots[0].v.v;
    }

    if (vReq > m_limits.vmax.v)
        vReq = m_limits.vmax.v;
    if (vReq < -m_limits.vmax.v)
        vReq = -m_limits.vmax.v;

    const double dvMax = m_limits.amax.v * dt;
    double vNew = vReq;
    if (vNew > m_v.v + dvMax)
        vNew = m_v.v + dvMax;
    if (vNew < m_v.v - dvMax)
        vNew = m_v.v - dvMax;

    double qNew = m_q.v + vNew * dt;
    if (qNew > m_limits.qMax.v)
        qNew = m_limits.qMax.v;
    if (qNew < m_limits.qMin.v)
        qNew = m_limits.qMin.v;

    m_a = MetresPerSecond2{(vNew - m_v.v) / dt};
    m_v = MetresPerSecond{vNew};
    m_q = Metres{qNew};

    out.q.count = 1;
    out.q.axisSlots[0] = AxisPositionSlot{m_axis, m_q, true};
    out.feedforwardVelocity.count = 1;
    out.feedforwardVelocity.axisSlots[0] = AxisVelocitySlot{m_axis, m_v, true};
    out.meta = in.intent.meta;
    out.meta.command = m_command;
    out.meta.generation = m_generation;
    return Result::ok();
}

void CspVelocityProxy::onConstrained(const ConstraintReport &report) noexcept
{
    // 用约束后命令更新积分状态，而不是实测位置。
    if (report.constrained.q.count > 0 && report.constrained.q.axisSlots[0].valid)
        m_q = report.constrained.q.axisSlots[0].q;
    if (report.constrained.feedforwardVelocity.count > 0
        && report.constrained.feedforwardVelocity.axisSlots[0].valid)
        m_v = report.constrained.feedforwardVelocity.axisSlots[0].v;
}

void CspVelocityProxy::requestStop(StopPolicy) noexcept
{
    m_stop = true;
}

void CspVelocityProxy::reset(const ResetContext &ctx) noexcept
{
    m_active = false;
    m_stop = false;
    if (ctx.qCmd.count > 0 && ctx.qCmd.axisSlots[0].valid)
        m_q = ctx.qCmd.axisSlots[0].q;
    if (ctx.vCmd.count > 0 && ctx.vCmd.axisSlots[0].valid)
        m_v = ctx.vCmd.axisSlots[0].v;
}

}  // namespace motion
