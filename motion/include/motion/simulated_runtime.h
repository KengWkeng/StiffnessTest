#ifndef MOTION_SIMULATED_RUNTIME_H
#define MOTION_SIMULATED_RUNTIME_H

#include "motion/constraints.h"
#include "motion/csp.h"
#include "motion/motion_service.h"
#include "motion/runtime.h"

#include <array>

namespace motion {

// 单轴或双轴模拟周期：用于无硬件测试硬顺序、超期积分限制与命令截止点。
class SimulatedRuntime final : public IEthercatRuntime {
public:
    SimulatedRuntime(DurationNs nominalCycle, DurationNs maxIntegrateDt) noexcept;

    void attachService(MotionService *svc) noexcept { m_svc = svc; }
    void attachAxis(IAxis *axis) noexcept;
    void attachPlayer(TrajectoryPlayer *player) noexcept { m_player = player; }
    void setGroupLimits(const GroupLimits &lim) noexcept { m_limits = lim; }

    // 测试注入：本拍唤醒相对网格的延迟。
    void setNextWakeDelay(DurationNs delay) noexcept { m_nextDelay = delay; }

    // 模拟异步 SDO：若 remaining budget 不足则推迟并返回 WouldBlockSend，不得置 sendCrowdedOut。
    Result tryAdvanceAsyncSdo(DurationNs needed) noexcept;

    Result cycleOnce() noexcept override;
    CycleContext lastCycle() const noexcept override { return m_clock.context(); }
    CycleBudget lastBudget() const noexcept override { return m_budget; }

    const PositionReference &lastOutput() const noexcept { return m_lastOut; }
    SafetyDecision lastSafety() const noexcept { return m_lastSafety; }

private:
    VirtualClock m_clock;
    MotionService *m_svc = nullptr;
    std::array<IAxis *, kMaxAxes> m_axes{};
    std::uint8_t m_axisCount = 0;
    TrajectoryPlayer *m_player = nullptr;
    GroupLimits m_limits{};
    DurationNs m_nextDelay{};
    DurationNs m_sdoNeeded{};
    bool m_sdoPending = false;
    CycleBudget m_budget{};
    PositionReference m_lastOut{};
    SafetyDecision m_lastSafety{};
};

}  // namespace motion

#endif  // MOTION_SIMULATED_RUNTIME_H
