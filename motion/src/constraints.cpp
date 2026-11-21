#include "motion/constraints.h"

#include <algorithm>
#include <cmath>

namespace motion {

namespace {

const AxisPositionSlot *findQ(const AxisPositions &set, AxisId id)
{
    for (std::uint8_t i = 0; i < set.count && i < kMaxAxes; ++i) {
        if (set.axisSlots[i].valid && set.axisSlots[i].axis == id)
            return &set.axisSlots[i];
    }
    return nullptr;
}

const AxisVelocitySlot *findV(const AxisVelocities &set, AxisId id)
{
    for (std::uint8_t i = 0; i < set.count && i < kMaxAxes; ++i) {
        if (set.axisSlots[i].valid && set.axisSlots[i].axis == id)
            return &set.axisSlots[i];
    }
    return nullptr;
}

const AxisLimitSet *findLim(const GroupLimits &lim, AxisId id)
{
    for (std::uint8_t i = 0; i < lim.count && i < kMaxAxes; ++i) {
        if (lim.axes[i].used && lim.axes[i].axis == id)
            return &lim.axes[i];
    }
    return nullptr;
}

}  // namespace

GroupConstraintOutput constrainGroup(const GroupLimits &limits, const GroupConstraintInput &in)
{
    GroupConstraintOutput out;
    out.q = in.requestedQ;
    out.v = in.requestedV;
    out.commonScale = 1.0;
    const double dt = in.dt.seconds();
    if (dt <= 0.0) {
        out.reasons = ConstraintFlag::InputInvalid;
        out.method = ExecutionMethod::Held;
        out.commonScale = 0.0;
        return out;
    }

    double scale = 1.0;
    ConstraintFlag reasons = ConstraintFlag::None;

    for (std::uint8_t i = 0; i < in.requestedQ.count && i < kMaxAxes; ++i) {
        const auto &slot = in.requestedQ.axisSlots[i];
        if (!slot.valid)
            continue;
        const AxisLimitSet *lim = findLim(limits, slot.axis);
        if (!lim)
            continue;
        const AxisPositionSlot *q0s = findQ(in.currentQCmd, slot.axis);
        const AxisVelocitySlot *v0s = findV(in.currentVCmd, slot.axis);
        const double q0 = q0s && q0s->valid ? q0s->q.v : slot.q.v;
        const double v0 = v0s && v0s->valid ? v0s->v.v : 0.0;
        const double qReq = slot.q.v;
        const double dq = qReq - q0;

        auto consider = [&](double maxAbsDq, ConstraintFlag flag) {
            if (maxAbsDq < 0.0)
                maxAbsDq = 0.0;
            if (std::fabs(dq) <= 1e-15)
                return;
            const double s = maxAbsDq / std::fabs(dq);
            if (s < scale) {
                scale = s;
                reasons = reasons | flag;
            }
        };

        const double qLo = lim->qMin.v - q0;
        const double qHi = lim->qMax.v - q0;
        if (dq >= 0.0)
            consider(qHi, ConstraintFlag::PositionLimit);
        else
            consider(-qLo, ConstraintFlag::PositionLimit);

        consider(lim->vmax.v * dt, ConstraintFlag::VelocityLimit);
        // |v - v0| <= amax * dt，v = dq/dt（用缩放后 dq）
        // |dq/dt - v0| <= amax*dt  => dq 落在 [v0*dt - amax*dt^2, v0*dt + amax*dt^2]
        const double dqMinA = v0 * dt - lim->amax.v * dt * dt;
        const double dqMaxA = v0 * dt + lim->amax.v * dt * dt;
        if (dq >= 0.0)
            consider(std::max(0.0, dqMaxA), ConstraintFlag::AccelerationLimit);
        else
            consider(std::max(0.0, -dqMinA), ConstraintFlag::AccelerationLimit);
    }

    if (scale < 0.0)
        scale = 0.0;
    if (scale > 1.0)
        scale = 1.0;

    out.commonScale = scale;
    out.reasons = reasons;
    if (scale < 1.0 - 1e-15) {
        out.method = (scale <= 1e-15) ? ExecutionMethod::Held : ExecutionMethod::Limited;
        if (scale < 1.0)
            out.reasons = reasons | ConstraintFlag::GroupSyncScale;
    }

    AxisPositions qOut{};
    AxisVelocities vOut{};
    for (std::uint8_t i = 0; i < in.requestedQ.count && i < kMaxAxes; ++i) {
        const auto &slot = in.requestedQ.axisSlots[i];
        if (!slot.valid)
            continue;
        const AxisPositionSlot *q0s = findQ(in.currentQCmd, slot.axis);
        const double q0 = q0s && q0s->valid ? q0s->q.v : slot.q.v;
        const double qNew = q0 + (slot.q.v - q0) * scale;
        AxisPositionSlot pq;
        pq.axis = slot.axis;
        pq.q = Metres{qNew};
        pq.valid = true;
        qOut.axisSlots[qOut.count++] = pq;
        AxisVelocitySlot pv;
        pv.axis = slot.axis;
        pv.v = MetresPerSecond{(qNew - q0) / dt};
        pv.valid = true;
        vOut.axisSlots[vOut.count++] = pv;
    }
    out.q = qOut;
    out.v = vOut;
    return out;
}

}  // namespace motion
