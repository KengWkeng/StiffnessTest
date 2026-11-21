#include "motion/runtime.h"

namespace motion {

VirtualClock::VirtualClock(DurationNs nominalCycle, DurationNs maxIntegrateDt) noexcept
    : m_nominal(nominalCycle), m_maxIntegrateDt(maxIntegrateDt)
{
    reset();
}

void VirtualClock::reset() noexcept
{
    m_grid = TimeNs{0};
    m_ctx = CycleContext{};
    m_ctx.dt = m_nominal;
    m_ctx.sdoBudgetRemaining = m_nominal;
}

void VirtualClock::advance(DurationNs actualWakeDelay) noexcept
{
    m_grid = m_grid + m_nominal;
    const CycleId next{m_ctx.id.value + 1};
    const TimeNs observed{m_grid.ns + actualWakeDelay.ns};
    bool clipped = false;
    DurationNs raw{m_nominal.ns + actualWakeDelay.ns};
    if (m_ctx.id.value == 0 && m_ctx.observed.ns == 0)
        raw = DurationNs{m_nominal.ns + actualWakeDelay.ns};
    else
        raw = DurationNs{observed.ns - m_ctx.observed.ns};

    DurationNs dt = clampIntegrateDt(raw, m_maxIntegrateDt, &clipped);
    std::uint32_t skipped = 0;
    if (actualWakeDelay.ns > m_nominal.ns && m_nominal.ns > 0)
        skipped = static_cast<std::uint32_t>(actualWakeDelay.ns / m_nominal.ns);

    CycleContext c;
    c.id = next;
    c.nominal = m_grid;
    c.observed = observed;
    c.dt = dt;
    c.wakeupJitter = actualWakeDelay;
    c.jitterAbs = DurationNs{actualWakeDelay.ns >= 0 ? actualWakeDelay.ns : -actualWakeDelay.ns};
    c.overdue = actualWakeDelay.ns > 0 || clipped;
    c.skippedCycles = skipped;
    c.sdoBudgetRemaining = m_nominal;  // 发送前再扣减
    m_ctx = c;
}

}  // namespace motion
