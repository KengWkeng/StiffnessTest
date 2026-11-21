#ifndef MOTION_STIFFNESS_ADAPT_H
#define MOTION_STIFFNESS_ADAPT_H

// 刚度试验对通用运动模块的适配契约。刚度是应用，不是运动核心依赖。
// 本头文件冻结后，experiment / 界面应按此接入，而不是继续让 UI 绕过执行器写设备。
//
// 坐标（应用 / 轴组策略，不写死在 CiA402 Profile 里）：
//   两轴向内为正；s = (qL + qR) / 2 为平均单侧进给，夹口总闭合量为 2s；
//   b = (qL - qR) / 2 为差动。阶段 B 保留平衡偏置，不强制绝对 q 相等。
//
// 控制律公式与平衡阈值均不由本模块选定或填入未验证数值；由应用在请求中提供，
// 并在文档中标明待确认。零力相等不算平衡。全程 CSP（模式 8），不切 CSV。
// 力 / 位移采集仍在非实时线程，经固定快照进入参考源，重复保持值不得冒充新测量。

#include "motion/command.h"
#include "motion/csp.h"
#include "motion/reference.h"
#include "motion/result.h"
#include "motion/types.h"

#include <cstdint>

namespace motion {

enum class StiffnessPhase : std::uint8_t {
    Idle = 0,
    ContactSeek,          // 接触建立，尚未宣称平衡
    Balancing,            // 阶段 A：速度意图 → CSP 代理
    BalanceQualified,     // 资格成立，尚未进入 B（自动或人工由应用决定）
    SynchronousLoading,   // 阶段 B
    Stopping,
    Faulted
};

enum class SampleQuality : std::uint8_t {
    Invalid = 0,
    HeldRepeat,  // 重复保持，不是新样本
    Fresh
};

struct ForceSample {
    Newtons value;
    TimeNs sourceTime;     // 传感器源时间戳，没有则为 0
    TimeNs receiveTime;
    std::uint64_t seq = 0;
    DurationNs age;
    SampleQuality quality = SampleQuality::Invalid;
    bool valid = false;
};

struct DisplacementSample {
    Metres value;
    TimeNs sourceTime;
    TimeNs receiveTime;
    std::uint64_t seq = 0;
    DurationNs age;
    SampleQuality quality = SampleQuality::Invalid;
    bool valid = false;
};

struct PairedForceSnapshot {
    ForceSample left;
    ForceSample right;
    DurationNs skew;       // |tL - tR|，软件插值不能创造真实同步采样
    bool pairable = false;
};

// 平衡资格所需判据。所有阈值由应用填写，本模块只检查字段是否被显式提供。
struct BalanceCriteria {
    bool contactThresholdProvided = false;
    Newtons contactThreshold;
    bool forceDifferenceProvided = false;
    Newtons forceDifferenceMax;
    bool velocitySettleProvided = false;
    MetresPerSecond velocitySettleMax;
    bool windowProvided = false;
    DurationNs stableWindow;
    bool sensorTimeoutProvided = false;
    DurationNs sensorTimeout;
};

inline bool balanceCriteriaComplete(const BalanceCriteria &c)
{
    return c.contactThresholdProvided && c.forceDifferenceProvided
        && c.velocitySettleProvided && c.windowProvided && c.sensorTimeoutProvided;
}

struct BalanceQuality {
    bool leftForceValid = false;
    bool rightForceValid = false;
    bool pairable = false;
    bool contactEstablished = false;
    bool forceDifferenceOk = false;
    bool velocitySettled = false;
    bool windowSatisfied = false;
    bool protectiveClear = false;
    bool qualified = false;  // 全部成立才为真；零力无接触不得为真
};

struct StiffnessFacadeRequest {
    AxisId left;
    AxisId right;
    BalanceCriteria criteria;
    // 阶段 B 的同步位移增量（物理量，两侧相同）。不在此填写未确认行程。
    bool loadingIncrementProvided = false;
    Metres loadingIncrement;
};

struct StiffnessFacadeStatus {
    StiffnessPhase phase = StiffnessPhase::Idle;
    BalanceQuality quality{};
    Metres s;  // 平均单侧进给
    Metres b;  // 差动偏置
    CommandId activeCommand;
};

// 坐标变换。qL、qR 必须已经是向内为正的应用坐标。
inline Metres meanFeed(Metres qL, Metres qR)
{
    return Metres{(qL.v + qR.v) * 0.5};
}

inline Metres differential(Metres qL, Metres qR)
{
    return Metres{(qL.v - qR.v) * 0.5};
}

inline Metres leftFromSb(Metres s, Metres b) { return Metres{s.v + b.v}; }
inline Metres rightFromSb(Metres s, Metres b) { return Metres{s.v - b.v}; }

// 门面：试验 / UI 只应调用这些入口。实现稍后可补全，接口自本次冻结。
class StiffnessFacade {
public:
    Result startBalance(const StiffnessFacadeRequest &req, CommandId id) noexcept;
    Result startSynchronousLoading(CommandId id) noexcept;
    Result requestStop(StopPolicy policy) noexcept;
    // 由应用根据其已提供的判据计算质量并写入。本模块不选定控制律，也不代填阈值。
    // qualified 仅当接触已建立且其余标志均为真时才被接受；零力相等不会被提升为合格。
    Result updateQuality(const BalanceQuality &quality) noexcept;
    StiffnessFacadeStatus status() const noexcept { return m_status; }

    // 应用在非 RT 侧写入采集快照；RT 只读复制。
    void writeForceSnapshot(const PairedForceSnapshot &snap) noexcept { m_force = snap; }
    PairedForceSnapshot forceSnapshot() const noexcept { return m_force; }

private:
    StiffnessFacadeStatus m_status{};
    PairedForceSnapshot m_force{};
    StiffnessFacadeRequest m_req{};
    bool m_haveReq = false;
};

}  // namespace motion

#endif  // MOTION_STIFFNESS_ADAPT_H
