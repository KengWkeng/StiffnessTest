#include "motion/planner.h"

#include <algorithm>
#include <cmath>

namespace motion {
namespace {

constexpr double kEps = 1e-12;

int sgn(double x)
{
    if (x > kEps)
        return 1;
    if (x < -kEps)
        return -1;
    return 0;
}

bool outsideLimits(Metres q, const TrajectoryLimits &lim)
{
    return q.v < lim.qMin.v - kEps || q.v > lim.qMax.v + kEps;
}

void pushKnot(TrajectorySegment &seg, DurationNs t, Metres q, MetresPerSecond v,
              MetresPerSecond2 a, MetresPerSecond3 j, SegmentPhase phase)
{
    if (seg.knotCount >= kMaxTrajectoryKnots)
        return;
    TrajectoryKnot k;
    k.t = t;
    k.q = q;
    k.v = v;
    k.a = a;
    k.j = j;
    k.phase = phase;
    seg.knots[seg.knotCount++] = k;
}

PlanResult fail(Status s, const char *why)
{
    PlanResult r;
    r.result = Result::err(s, why);
    return r;
}

// 在时间区间上用恒定 jerk 前进。
void integrate(double dt, double &q, double &v, double &a, double j)
{
    q += v * dt + 0.5 * a * dt * dt + (1.0 / 6.0) * j * dt * dt * dt;
    v += a * dt + 0.5 * j * dt * dt;
    a += j * dt;
}

PlanResult planTrapezoid(const PlanRequest &req)
{
    const double q0 = req.start.q.v;
    const double v0 = req.start.v.v;
    const double q1 = req.end.q.v;
    const double v1 = req.endVelocitySpecified ? req.end.v.v : 0.0;
    const double vmax = req.limits.vmax.v;
    const double amax = req.limits.amax.v;

    if (!(vmax > 0.0) || !(amax > 0.0))
        return fail(Status::InvalidArgument, "trapezoid requires vmax>0 and amax>0");
    if (std::fabs(v0) > vmax + kEps || std::fabs(v1) > vmax + kEps)
        return fail(Status::Infeasible, "boundary velocity exceeds vmax (not relaxed)");
    if (outsideLimits(req.start.q, req.limits) || outsideLimits(req.end.q, req.limits))
        return fail(Status::Infeasible, "start or end outside position limits");

    PlanResult out;
    out.segment.valid = true;
    out.segment.kind = PlannerKind::Trapezoid;
    out.segment.configGeneration = req.configGeneration;
    out.segment.axisGroup = req.axisGroup;
    out.segment.axis = req.axis;
    out.segment.start = req.start;
    out.segment.end = req.end;
    out.segment.end.v = MetresPerSecond{v1};
    out.segment.end.a = MetresPerSecond2{0.0};
    out.segment.limitsUsed = req.limits;

    const double D = q1 - q0;
    if (std::fabs(D) <= kEps && std::fabs(v0) <= kEps && std::fabs(v1) <= kEps) {
        out.segment.duration = DurationNs{0};
        pushKnot(out.segment, DurationNs{0}, req.start.q, MetresPerSecond{0},
                 MetresPerSecond2{0}, MetresPerSecond3{0}, SegmentPhase::Idle);
        out.segment.end = out.segment.start;
        return out;
    }
    if (std::fabs(D) <= kEps)
        return fail(Status::Infeasible, "zero displacement cannot change velocity");

    const int dir = sgn(D);
    // 仅用 amax 把速度从 v0 改到 v1 所需的最短路程。短于该距离则不可行，不得放宽 amax。
    const double dMin = std::fabs(v0 * v0 - v1 * v1) / (2.0 * amax);
    if (std::fabs(D) + kEps < dMin)
        return fail(Status::Infeasible, "distance too short for velocity change at amax");
    const double vp2 = static_cast<double>(dir) * amax * D + 0.5 * (v0 * v0 + v1 * v1);
    if (vp2 < -kEps)
        return fail(Status::Infeasible, "distance too short for velocity change at amax");

    double vp = static_cast<double>(dir) * std::sqrt(std::max(0.0, vp2));
    bool cruise = false;
    if (std::fabs(vp) > vmax + kEps) {
        vp = static_cast<double>(dir) * vmax;
        cruise = true;
    }

    // 加速段 / 减速段时间（a 与方向一致时加速）。
    const double ta = std::fabs(vp - v0) / amax;
    const double td = std::fabs(vp - v1) / amax;
    const double da = 0.5 * (v0 + vp) * ta;
    const double dd = 0.5 * (vp + v1) * td;
    double tc = 0.0;
    if (cruise) {
        const double dc = D - da - dd;
        if (dc * static_cast<double>(dir) < -1e-9)
            return fail(Status::Infeasible, "cruise distance negative after clamping vmax");
        tc = (std::fabs(vp) > kEps) ? (dc / vp) : 0.0;
        if (tc < 0.0)
            return fail(Status::Infeasible, "infeasible cruise time");
    } else {
        out.segment.skippedCruise = true;
    }

    const double t_acc_end = ta;
    const double t_cruise_end = ta + tc;
    const double t_total = ta + tc + td;
    const double aAcc = (vp - v0) >= 0.0 ? amax : -amax;
    const double aDec = (v1 - vp) >= 0.0 ? amax : -amax;

    // 每个结点记录“从此处开始的段加速度”，梯形允许加速度阶跃。
    double q = q0, v = v0, acc = 0.0;
    const double a0 = ta > kEps ? aAcc : (tc > kEps ? 0.0 : aDec);
    const SegmentPhase p0 = ta > kEps ? SegmentPhase::AccelHold
                                      : (tc > kEps ? SegmentPhase::Cruise : SegmentPhase::DecelHold);
    pushKnot(out.segment, DurationNs{0}, Metres{q}, MetresPerSecond{v},
             MetresPerSecond2{a0}, MetresPerSecond3{0}, p0);

    if (ta > kEps) {
        acc = aAcc;
        integrate(ta, q, v, acc, 0.0);
        v = vp;
        const double aNext = tc > kEps ? 0.0 : aDec;
        const SegmentPhase pNext = tc > kEps ? SegmentPhase::Cruise : SegmentPhase::DecelHold;
        pushKnot(out.segment, DurationNs{static_cast<std::int64_t>(t_acc_end * 1e9 + 0.5)},
                 Metres{q}, MetresPerSecond{v}, MetresPerSecond2{aNext}, MetresPerSecond3{0}, pNext);
    }
    if (tc > kEps) {
        acc = 0.0;
        integrate(tc, q, v, acc, 0.0);
        v = vp;
        pushKnot(out.segment, DurationNs{static_cast<std::int64_t>(t_cruise_end * 1e9 + 0.5)},
                 Metres{q}, MetresPerSecond{v}, MetresPerSecond2{aDec}, MetresPerSecond3{0},
                 SegmentPhase::DecelHold);
    }
    if (td > kEps) {
        acc = aDec;
        integrate(td, q, v, acc, 0.0);
        v = v1;
        q = q1;  // 终点位置以请求为准，不做编码器吸附
        pushKnot(out.segment, DurationNs{static_cast<std::int64_t>(t_total * 1e9 + 0.5)},
                 Metres{q}, MetresPerSecond{v}, MetresPerSecond2{0}, MetresPerSecond3{0},
                 SegmentPhase::Idle);
    } else {
        q = q1;
        v = v1;
        if (out.segment.knotCount == 0
            || out.segment.knots[out.segment.knotCount - 1].t.ns
                != static_cast<std::int64_t>(t_total * 1e9 + 0.5)) {
            pushKnot(out.segment, DurationNs{static_cast<std::int64_t>(t_total * 1e9 + 0.5)},
                     Metres{q}, MetresPerSecond{v}, MetresPerSecond2{0}, MetresPerSecond3{0},
                     SegmentPhase::Idle);
        }
    }

    out.segment.duration = DurationNs{static_cast<std::int64_t>(t_total * 1e9 + 0.5)};
    out.segment.end.q = Metres{q1};
    out.segment.end.v = MetresPerSecond{v1};
    return out;
}

PlanResult planSCurve(const PlanRequest &req)
{
    const double q0 = req.start.q.v;
    const double v0 = req.start.v.v;
    const double a0 = req.start.a.v;
    const double q1 = req.end.q.v;
    const double v1 = req.endVelocitySpecified ? req.end.v.v : 0.0;
    const double vmax = req.limits.vmax.v;
    const double amax = req.limits.amax.v;
    const double jmax = req.limits.jmax.v;

    if (!(vmax > 0.0) || !(amax > 0.0) || !(jmax > 0.0))
        return fail(Status::InvalidArgument, "s-curve requires vmax>0, amax>0 and jmax>0");
    if (std::fabs(v0) > kEps || std::fabs(v1) > kEps || std::fabs(a0) > kEps || std::fabs(req.end.a.v) > kEps)
        return fail(Status::Unsupported,
                    "s-curve first slice is rest-to-rest only (nonzero boundary not silently planned)");
    if (std::fabs(v0) > vmax + kEps || std::fabs(v1) > vmax + kEps)
        return fail(Status::Infeasible, "boundary velocity exceeds vmax (not relaxed)");
    if (outsideLimits(req.start.q, req.limits) || outsideLimits(req.end.q, req.limits))
        return fail(Status::Infeasible, "start or end outside position limits");

    const double D = q1 - q0;
    if (std::fabs(D) <= kEps) {
        PlanResult out;
        out.segment.valid = true;
        out.segment.kind = PlannerKind::SCurve;
        out.segment.configGeneration = req.configGeneration;
        out.segment.axisGroup = req.axisGroup;
        out.segment.axis = req.axis;
        out.segment.start = req.start;
        out.segment.end = req.start;
        out.segment.limitsUsed = req.limits;
        out.segment.duration = DurationNs{0};
        pushKnot(out.segment, DurationNs{0}, req.start.q, MetresPerSecond{0},
                 MetresPerSecond2{0}, MetresPerSecond3{0}, SegmentPhase::Idle);
        return out;
    }

    const int dir = sgn(D);
    const double J = static_cast<double>(dir) * jmax;
    const double absD = std::fabs(D);

    // 七段对称 rest-to-rest。jerk 定义为分段恒定，加速度分段线性。
    // 先检查能否达到 amax：Tj0 = amax/jmax，若在 Tj 内速度已到 vmax 则缩短峰值加速度。
    double A = amax;
    double Tj = A / jmax;
    if (jmax * vmax < A * A - kEps) {
        // 达不到 amax：峰值加速度 Ap = sqrt(vmax * jmax)
        A = std::sqrt(vmax * jmax);
        Tj = A / jmax;
    }

    double Ta = 0.0;  // 恒加速度平台
    if (A > kEps && vmax / A > Tj + kEps)
        Ta = vmax / A - Tj;

    // 加速段（三小段）结束时速度
    // v_acc = A * (Ta + Tj)
    double v_acc = A * (Ta + Tj);
    if (v_acc > vmax + 1e-9)
        return fail(Status::Infeasible, "internal s-curve velocity exceeds vmax");

    // 加速段位移
    const double d_acc = 0.5 * v_acc * (2.0 * Tj + Ta);
    double Tv = 0.0;
    if (2.0 * d_acc < absD - kEps) {
        Tv = (absD - 2.0 * d_acc) / v_acc;
    } else if (2.0 * d_acc > absD + kEps) {
        // 无巡航，缩短峰值速度。对称剖面：无 Ta 或缩短 Ta。
        Tv = 0.0;
        // 若仍有加速度平台：d = v * (Tj + Ta/2) * 2，v = A*(Ta+Tj)
        // 先尝试保留 A，缩短 Ta。
        // 2 * 0.5 * A*(Ta+Tj) * (2*Tj+Ta) = absD
        // A * (Ta+Tj) * (2*Tj+Ta) = absD
        // 令 x = Ta+Tj >= Tj，A * x * (x + Tj) = absD
        const double disc = Tj * Tj + 4.0 * absD / A;
        if (disc < 0.0)
            return fail(Status::Infeasible, "s-curve reduced-peak discriminant negative");
        const double x = 0.5 * (-Tj + std::sqrt(disc));
        if (x >= Tj - 1e-9) {
            Ta = x - Tj;
            if (Ta < 0.0)
                Ta = 0.0;
        } else {
            // 达不到 A，令 Ta=0，求 Tj 使 2 * (0.5 * (J*Tj^2) * 2*Tj) = absD
            // v_acc = J * Tj^2，d_acc = 0.5 * v_acc * 2*Tj = J * Tj^3
            // 2 * d_acc = 2 J Tj^3 = absD，Tj = cbrt(absD / (2 jmax))
            Ta = 0.0;
            Tj = std::cbrt(absD / (2.0 * jmax));
            A = jmax * Tj;
            if (A > amax + 1e-9)
                return fail(Status::Infeasible, "s-curve would exceed amax (not relaxed)");
        }
        v_acc = A * (Ta + Tj);
        if (v_acc > vmax + 1e-9)
            return fail(Status::Infeasible, "s-curve reduced profile exceeds vmax (not relaxed)");
    }

    PlanResult out;
    out.segment.valid = true;
    out.segment.kind = PlannerKind::SCurve;
    out.segment.configGeneration = req.configGeneration;
    out.segment.axisGroup = req.axisGroup;
    out.segment.axis = req.axis;
    out.segment.start = req.start;
    out.segment.end = req.end;
    out.segment.end.v = MetresPerSecond{0};
    out.segment.end.a = MetresPerSecond2{0};
    out.segment.limitsUsed = req.limits;
    out.segment.skippedCruise = (Tv <= kEps);
    out.segment.skippedAccelHold = (Ta <= kEps);
    out.segment.skippedDecelHold = (Ta <= kEps);

    double q = q0, v = 0.0, a = 0.0;
    double t = 0.0;
    const auto knot = [&](SegmentPhase phase) {
        pushKnot(out.segment, DurationNs{static_cast<std::int64_t>(t * 1e9 + 0.5)},
                 Metres{q}, MetresPerSecond{v}, MetresPerSecond2{a}, MetresPerSecond3{0}, phase);
    };
    knot(SegmentPhase::AccelJerk);
    // 1 +j
    integrate(Tj, q, v, a, J);
    t += Tj;
    knot(Ta > kEps ? SegmentPhase::AccelHold : SegmentPhase::AccelJerkDown);
    // 2 +A hold
    if (Ta > kEps) {
        integrate(Ta, q, v, a, 0.0);
        t += Ta;
        knot(SegmentPhase::AccelJerkDown);
    }
    // 3 -j
    integrate(Tj, q, v, a, -J);
    a = 0.0;
    t += Tj;
    knot(Tv > kEps ? SegmentPhase::Cruise : SegmentPhase::DecelJerk);
    // 4 cruise
    if (Tv > kEps) {
        integrate(Tv, q, v, a, 0.0);
        t += Tv;
        knot(SegmentPhase::DecelJerk);
    }
    // 5 -j
    integrate(Tj, q, v, a, -J);
    t += Tj;
    knot(Ta > kEps ? SegmentPhase::DecelHold : SegmentPhase::DecelJerkUp);
    // 6 -A hold
    if (Ta > kEps) {
        integrate(Ta, q, v, a, 0.0);
        t += Ta;
        knot(SegmentPhase::DecelJerkUp);
    }
    // 7 +j
    integrate(Tj, q, v, a, J);
    a = 0.0;
    v = 0.0;
    q = q1;
    t += Tj;
    knot(SegmentPhase::Idle);

    out.segment.duration = DurationNs{static_cast<std::int64_t>(t * 1e9 + 0.5)};
    return out;
}

}  // namespace

PlanResult prepareTrajectory(const PlanRequest &request)
{
    if (request.kind == PlannerKind::Trapezoid)
        return planTrapezoid(request);
    if (request.kind == PlannerKind::SCurve)
        return planSCurve(request);
    return fail(Status::Unsupported, "unknown planner kind");
}

SampledPoint sampleTrajectory(const TrajectorySegment &seg, DurationNs t)
{
    SampledPoint p;
    if (!seg.valid || seg.knotCount == 0) {
        p.clamped = true;
        p.ended = true;
        return p;
    }
    DurationNs tt = t;
    if (tt.ns < 0) {
        tt.ns = 0;
        p.clamped = true;
    }
    if (tt.ns >= seg.duration.ns) {
        tt = seg.duration;
        p.clamped = t.ns != seg.duration.ns;
        p.ended = true;
        const TrajectoryKnot &e = seg.knots[seg.knotCount - 1];
        p.q = e.q;
        p.v = e.v;
        p.a = e.a;
        p.j = e.j;
        p.phase = e.phase;
        return p;
    }

    std::uint8_t i = 0;
    while (i + 1 < seg.knotCount && seg.knots[i + 1].t.ns <= tt.ns)
        ++i;
    const TrajectoryKnot &a = seg.knots[i];
    const double dt = (tt.ns - a.t.ns) * 1e-9;
    // 由本段起点状态与该段 jerk 积分。jerk 取本段 phase 对应的常量。
    double j = 0.0;
    if (seg.kind == PlannerKind::SCurve) {
        const int dir = (seg.end.q.v >= seg.start.q.v) ? 1 : -1;
        const double jmag = std::fabs(seg.limitsUsed.jmax.v);
        switch (a.phase) {
        case SegmentPhase::AccelJerk:
        case SegmentPhase::DecelJerkUp:
            j = static_cast<double>(dir) * jmag;
            break;
        case SegmentPhase::AccelJerkDown:
        case SegmentPhase::DecelJerk:
            j = -static_cast<double>(dir) * jmag;
            break;
        default:
            j = 0.0;
            break;
        }
    }
    double q = a.q.v, v = a.v.v, acc = a.a.v;
    integrate(dt, q, v, acc, j);
    p.q = Metres{q};
    p.v = MetresPerSecond{v};
    p.a = MetresPerSecond2{acc};
    p.j = MetresPerSecond3{j};
    p.phase = a.phase;
    return p;
}

}  // namespace motion
