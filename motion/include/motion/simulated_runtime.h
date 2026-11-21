#ifndef MOTION_SIMULATED_RUNTIME_H
#define MOTION_SIMULATED_RUNTIME_H

#include "motion/constraints.h"
#include "motion/csp.h"
#include "motion/motion_service.h"
#include "motion/runtime.h"
#include <array>

namespace motion {

// 仅描述本拍软件事实。反馈来自测试脚本，永远不提升为硬件反馈。
struct SimulatedTickReport {
    Result result = Result::err(Status::NotActive, "no synthetic tick");
    Result ingressResult;
    Result outputResult = Result::err(Status::NotActive, "no output attempted this tick");
    AxisFeedback feedback;
    ExecutionMethod constraintMethod = ExecutionMethod::Held;
    double constraintScale = 0;
    Metres coordinateUlp;           // 片段坐标包围量级的向外ULP，非传感器分辨率。
    Metres sampleRoundoffBound;     // 单个位置采样的数值包络，单位m。
    Metres numericPositionBudget;  // 舍入/已观测残差的一拍上界，单位m。
    Metres numericPositionResidual;// requested - constrained，保留符号。
    Metres numericScaleResidual;   // |dq|*(1-scale)，不能只看无量纲scale。
    double numericBudgetFraction = 0; // budget / min(vmax*dt,amax*dt^2)。
    bool numericModelEvaluated = false;
    bool numericEnvelopeAccepted = false;
    bool numericLimitedAccepted = false;
    CommandState commandState = CommandState::Rejected;
    bool commandStateValid = false;
    bool feedbackAccepted = false;
    bool outputAttempted = false;
    bool outputApplied = false;
    bool referenceFinished = false;
    bool frozen = false;
    bool hardwareFeedbackValid = false;
};

// 显式synthetic装配，单一串行owner独占service/player/axis的使用期。
// 不接Backend同步ack、不提供线程间IPC；借用对象必须比runtime的使用期长。
// 本切片只允许单轴；双轴在任何apply前拒绝。没有真实402/PDO/时钟同步。
class SimulatedRuntime final : public IEthercatRuntime {
public:
    SimulatedRuntime(DurationNs nominalCycle, DurationNs maxIntegrateDt) noexcept;
    void attachService(MotionService *svc) noexcept { m_svc = svc; }
    void attachAxis(IAxis *axis) noexcept;
    void attachPlayer(TrajectoryPlayer *player) noexcept { m_player = player; }
    void setGroupLimits(const GroupLimits &lim) noexcept { m_limits = lim; }
    Result setFeedbackMaxAge(DurationNs age) noexcept;

    // 已准备轨迹保存在player内；仅本地绑定票据与显式初态，不改信封载荷协议。
    // 入队成功不等于Accepted；新绑定前排空旧入口/回执，防止同ID旧回执混淆。
    // owner须经takeReceipt排空回执，随后tick才可执行。
    Result submitPrepared(const CommandEnvelope &command, const InitialCommandState &initial) noexcept;
    Result cancelPrepared() noexcept;
    bool takeReceipt(CommandReceipt *receipt) noexcept;

    void setNextWakeDelay(DurationNs delay) noexcept { m_nextDelay = delay; }
    Result tryAdvanceAsyncSdo(DurationNs needed) noexcept;
    Result cycleOnce() noexcept override;
    CycleContext lastCycle() const noexcept override { return m_clock.context(); }
    CycleBudget lastBudget() const noexcept override { return m_budget; }
    // 只保留最后一次apply成功的参考；本拍是否真的尝试/成功必须另看lastTick。
    const PositionReference &lastOutput() const noexcept { return m_lastOut; }
    SafetyDecision lastSafety() const noexcept { return m_lastSafety; }
    Result lastOutputResult() const noexcept { return m_lastOutputResult; }
    const SimulatedTickReport &lastTick() const noexcept { return m_tick; }
    static constexpr const char *source() noexcept { return "TEST_SYNTHETIC_TICK"; }

private:
    Result fail(Result result, CycleId cycle) noexcept;
    Result checkInputs(const CycleContext &cycle, const AxisFeedback &feedback) const noexcept;
    Result publish(Result result, const CycleContext &cycle) noexcept;
    VirtualClock m_clock;
    bool m_clockValid = false;
    MotionService *m_svc = nullptr;
    std::array<IAxis *, kMaxAxes> m_axes{};
    std::uint8_t m_axisCount = 0;
    bool m_axisOverflow = false;
    TrajectoryPlayer *m_player = nullptr;
    GroupLimits m_limits{};
    DurationNs m_feedbackMaxAge{}; // 0为未配置，禁止默认为某个现场阈值。
    CommandEnvelope m_command{};
    InitialCommandState m_initial{};
    bool m_bound = false, m_admissionConsumed = false, m_started = false;
    bool m_finishPending = false;
    Result m_admissionResult;
    bool m_haveSample = false;
    std::uint64_t m_lastSampleSeq = 0;
    TimeNs m_lastSampleTime{};
    // 仅成功apply后提交：原始参考的离散差分与实际输出误差必须可追溯。
    Metres m_previousRequestedQ;
    MetresPerSecond m_previousRequestedStepV;
    DurationNs m_nextDelay{};
    DurationNs m_sdoNeeded{};
    bool m_sdoPending = false;
    CycleBudget m_budget{};
    PositionReference m_lastOut{};
    SafetyDecision m_lastSafety{};
    SimulatedTickReport m_tick{};
    Result m_lastOutputResult = Result::err(Status::NotActive, "no output attempted");
};

}  // namespace motion
#endif  // MOTION_SIMULATED_RUNTIME_H
