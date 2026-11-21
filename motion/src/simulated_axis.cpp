#include "motion/axis.h"

#include <cmath>

namespace motion {

SimulatedAxis::SimulatedAxis(AxisId id, DriveProfile profile, Kinematics kin) noexcept
    : m_id(id), m_profile(profile), m_kin(kin)
{
    m_fb.axis = id;
    m_cmd.axis = id;
}

void SimulatedAxis::setOperational(bool on) noexcept
{
    m_fb.operational = on;
    m_fb.enabled402 = on;
    m_fb.busValid = on;
    m_fb.positionValid = on;
}

Result SimulatedAxis::applyPositionCommand(const CycleContext &cycle,
                                           Metres qCmd,
                                           MetresPerSecond vCmd,
                                           MetresPerSecond2 aCmd) noexcept
{
    if (m_fault)
        return Result::err(Status::Faulted, m_fault);
    if (!kinematicsConfigured(m_kin))
        return Result::err(Status::CapabilityMissing, "kinematics not configured");

    std::int32_t counts = 0;
    if (!metresToCounts(m_kin, qCmd, &counts))
        return Result::err(Status::Infeasible, "command position cannot be represented in counts");

    Metres qAct;
    if (!countsToMetres(m_kin, counts, &qAct))
        return Result::err(Status::Faulted, "failed to map counts back to metres");

    MetresPerSecond vAct{};
    bool vValid = false;
    VelocitySource src = VelocitySource::None;
    if (m_havePrev && cycle.dt.ns > 0 && m_fb.positionValid) {
        // 仅用两个有效同源位置与对应时间间隔。
        const double dt = cycle.dt.seconds();
        if (dt > 0.0) {
            vAct = MetresPerSecond{(qAct.v - m_prevQ.v) / dt};
            vValid = true;
            src = VelocitySource::PositionDifference;
        }
    }

    m_counts = counts;
    m_cmd.axis = m_id;
    m_cmd.qCmd = qCmd;
    m_cmd.vCmd = vCmd;
    m_cmd.aCmd = aCmd;
    m_cmd.valid = true;

    m_prevQ = qAct;
    m_prevTime = cycle.nominal;
    m_havePrev = true;

    m_fb.axis = m_id;
    m_fb.q = qAct;
    m_fb.v = vAct;
    m_fb.velocitySource = src;
    m_fb.seq += 1;
    m_fb.sampleTime = cycle.nominal;
    m_fb.age = DurationNs{0};
    m_fb.positionValid = true;
    m_fb.velocityValid = vValid;
    m_fb.followingError = Metres{qAct.v - qCmd.v};
    m_fb.followingErrorValid = true;
    return Result::ok();
}

void SimulatedAxis::latchFault(const char *reason) noexcept
{
    m_fault = reason ? reason : "axis fault";
    m_fb.enabled402 = false;
}

}  // namespace motion
