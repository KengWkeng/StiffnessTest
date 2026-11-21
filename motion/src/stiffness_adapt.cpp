#include "motion/stiffness_adapt.h"

#include <cmath>

namespace motion {

Result StiffnessFacade::startBalance(const StiffnessFacadeRequest &req, CommandId id) noexcept
{
    if (id.value == 0)
        return Result::err(Status::InvalidArgument, "command id must be nonzero");
    if (!balanceCriteriaComplete(req.criteria))
        return Result::err(Status::InvalidArgument,
                           "balance criteria incomplete; application must provide thresholds, this module does not fill unverified values");
    if (m_status.phase == StiffnessPhase::SynchronousLoading
        || m_status.phase == StiffnessPhase::Balancing
        || m_status.phase == StiffnessPhase::ContactSeek)
        return Result::err(Status::Rejected, "already in a loading phase; no silent auto-return");

    m_req = req;
    m_haveReq = true;
    m_status = StiffnessFacadeStatus{};
    m_status.phase = StiffnessPhase::ContactSeek;
    m_status.activeCommand = id;
    m_status.quality = BalanceQuality{};
    return Result::ok();
}

Result StiffnessFacade::startSynchronousLoading(CommandId id) noexcept
{
    if (!m_haveReq)
        return Result::err(Status::NotActive, "startBalance was not called");
    if (m_status.phase != StiffnessPhase::BalanceQualified)
        return Result::err(Status::Rejected,
                           "synchronous loading requires BalanceQualified; automatic entry into phase B is not assumed");
    if (!m_req.loadingIncrementProvided)
        return Result::err(Status::InvalidArgument, "loading increment must be provided by the application");
    m_status.phase = StiffnessPhase::SynchronousLoading;
    m_status.activeCommand = id;
    return Result::ok();
}

Result StiffnessFacade::requestStop(StopPolicy) noexcept
{
    if (m_status.phase == StiffnessPhase::Idle)
        return Result::err(Status::NotActive, "nothing to stop");
    m_status.phase = StiffnessPhase::Stopping;
    return Result::ok();
}

Result StiffnessFacade::updateQuality(const BalanceQuality &quality) noexcept
{
    if (!m_haveReq)
        return Result::err(Status::NotActive, "startBalance was not called");
    if (m_status.phase == StiffnessPhase::Stopping || m_status.phase == StiffnessPhase::Faulted
        || m_status.phase == StiffnessPhase::Idle)
        return Result::err(Status::Rejected, "quality updates ignored in this phase");

    BalanceQuality q = quality;
    // 零力/无接触不得视为平衡。
    if (!q.contactEstablished)
        q.qualified = false;
    const bool all = q.leftForceValid && q.rightForceValid && q.pairable && q.contactEstablished
        && q.forceDifferenceOk && q.velocitySettled && q.windowSatisfied && q.protectiveClear;
    q.qualified = all;

    m_status.quality = q;
    if (q.qualified && (m_status.phase == StiffnessPhase::ContactSeek
                        || m_status.phase == StiffnessPhase::Balancing))
        m_status.phase = StiffnessPhase::BalanceQualified;
    else if (!q.contactEstablished && m_status.phase == StiffnessPhase::ContactSeek)
        ;  // 仍在寻找接触
    else if (!q.qualified && m_status.phase == StiffnessPhase::ContactSeek && q.contactEstablished)
        m_status.phase = StiffnessPhase::Balancing;
    // 已合格后质量跌落：不自动回 A，也不自动进 B。
    return Result::ok();
}

}  // namespace motion
