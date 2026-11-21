#ifndef MOTION_SAFETY_H
#define MOTION_SAFETY_H

// SafetySupervisor 在同一周期、统一发送之前做最终裁决。
// 本模块的停止是软件策略，不是硬件 STO / 急停，也不是已认证安全功能。

#include "motion/constraints.h"
#include "motion/reference.h"
#include "motion/result.h"
#include "motion/types.h"

#include <cstdint>

namespace motion {

enum class SafetyVerdict : std::uint8_t {
    Allow = 0,
    Limit,
    ControlledStop,
    ProtectiveStop,
    Hold,
    FaultLatch
};

struct SafetyInput {
    GroupConstraintOutput constrained;
    bool busValid = true;
    bool inputsFresh = true;
    bool commandValid = true;
    bool followingErrorExcess = false;
    bool protectiveStopLatched = false;
    bool heartbeatOk = true;
    StopPolicy preferredStop = StopPolicy::ControlledDecel;
};

struct SafetyDecision {
    SafetyVerdict verdict = SafetyVerdict::Allow;
    GroupConstraintOutput output;
    StopPolicy stopPolicy = StopPolicy::ControlledDecel;
    const char *reason = nullptr;
};

class SafetySupervisor {
public:
    SafetyDecision adjudicate(const CycleContext &cycle, const SafetyInput &in) noexcept;

    void latchProtectiveStop(const char *reason) noexcept;
    void clearProtectiveStop() noexcept;  // 仅清除锁存许可，不自动回零或续跑
    bool protectiveStopLatched() const noexcept { return m_protective; }
    const char *latchReason() const noexcept { return m_reason; }

private:
    bool m_protective = false;
    const char *m_reason = nullptr;
};

}  // namespace motion

#endif  // MOTION_SAFETY_H
