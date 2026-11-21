#include "motion/safety.h"

namespace motion {

void SafetySupervisor::latchProtectiveStop(const char *reason) noexcept
{
    m_protective = true;
    m_reason = reason ? reason : kSoftwareStopIsNotSto;
}

void SafetySupervisor::clearProtectiveStop() noexcept
{
    // 只清锁存，不自动回零、不自动续跑。
    m_protective = false;
    m_reason = nullptr;
}

SafetyDecision SafetySupervisor::adjudicate(const CycleContext &, const SafetyInput &in) noexcept
{
    SafetyDecision d;
    d.output = in.constrained;
    d.stopPolicy = in.preferredStop;

    if (m_protective || in.protectiveStopLatched) {
        d.verdict = SafetyVerdict::ProtectiveStop;
        d.output.method = ExecutionMethod::Stopped;
        d.output.commonScale = 0.0;
        d.reason = m_reason ? m_reason : (in.protectiveStopLatched ? "protective stop latched"
                                                                  : kSoftwareStopIsNotSto);
        return d;
    }
    if (!in.heartbeatOk || !in.busValid) {
        latchProtectiveStop(!in.heartbeatOk ? "heartbeat lost (software protective stop, not STO)"
                                           : "bus invalid (software protective stop, not STO)");
        d.verdict = SafetyVerdict::ProtectiveStop;
        d.output.method = ExecutionMethod::Stopped;
        d.output.commonScale = 0.0;
        d.reason = m_reason;
        return d;
    }
    if (!in.commandValid || !in.inputsFresh) {
        d.verdict = SafetyVerdict::Hold;
        d.output.method = ExecutionMethod::Held;
        d.reason = !in.commandValid ? "no valid command this cycle"
                                    : "inputs not fresh; not treated as valid closed loop";
        return d;
    }
    if (in.followingErrorExcess) {
        d.verdict = SafetyVerdict::ControlledStop;
        d.stopPolicy = StopPolicy::ControlledDecel;
        d.output.method = ExecutionMethod::Stopped;
        d.reason = "following error excess; controlled software stop";
        return d;
    }
    if (in.constrained.method == ExecutionMethod::Limited
        || in.constrained.method == ExecutionMethod::Held) {
        d.verdict = SafetyVerdict::Limit;
        d.reason = "output already limited by group constraints";
        return d;
    }
    d.verdict = SafetyVerdict::Allow;
    d.reason = nullptr;
    return d;
}

}  // namespace motion
