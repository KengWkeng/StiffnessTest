#ifndef STIFFNESS_MOTION_BRIDGE_H
#define STIFFNESS_MOTION_BRIDGE_H

// 刚度试验对冻结运动接口的应用侧桥接（不依赖 Qt）。
// 试验与界面只应通过本桥接使用 MotionClient 与 StiffnessFacade，
// 不得把周期对象交给界面，也不得让界面绕过执行器直接写设备。
// 本桥接不选定控制律，不代填未验证阈值，不自动进入阶段 B。
// 软件停止不是硬件 STO / 急停。

#include "motion/client.h"
#include "motion/command.h"
#include "motion/motion_service.h"
#include "motion/result.h"
#include "motion/stiffness_adapt.h"
#include "motion/types.h"
#include "motion/units.h"

#include <cstdint>

namespace stiffness {

struct SensorCache {
    motion::DisplacementSample disp[2]{};
    motion::ForceSample force[2]{};
};

struct CoordinateStatus {
    motion::Metres qL{};
    motion::Metres qR{};
    motion::Metres s{};  // 平均单侧进给；夹口总闭合量为 2s
    motion::Metres b{};  // 差动偏置；阶段 B 应保留
    // true：来自向内为正的应用轴坐标；false：仅传感器读数，不能自动当作电机 q
    bool fromApplicationAxes = false;
    bool valid = false;
};

class StiffnessMotionBridge {
public:
    StiffnessMotionBridge();

    motion::MotionClient &client() noexcept { return m_client; }
    motion::StiffnessFacade &facade() noexcept { return m_facade; }
    motion::MotionService &service() noexcept { return m_service; }

    // 判据不完整时失败，不代填阈值。成功后经 MotionClient 提交 StartBalance。
    motion::Result startBalance(const motion::StiffnessFacadeRequest &req);
    // 仅当门面已处于 BalanceQualified 且应用已提供加载增量时进入 B；不自动进入。
    motion::Result startSynchronousLoading();
    // 软件受控停止。不是硬件 STO，也不自动回零。
    motion::Result requestSoftwareStop(motion::StopPolicy policy);
    motion::Result protectiveStop(const char *reason);

    // 非实时采集写入。重复序号视为 HeldRepeat，不得冒充新测量。
    void noteDisplacement(int side, double valueMm, std::int64_t receiveTimeMs,
                          std::uint64_t seq, bool valid, motion::TimeNs now);
    void noteForce(int side, double valueN, std::int64_t receiveTimeMs,
                   std::uint64_t seq, motion::TimeNs now);

    // 用应用已提供的判据评估质量并写入门面。判据不完整则失败。
    // 速度由调用方提供（可用同源有效样本对时间差分）；未提供则速度未沉降，不能因此合格。
    // 阶段 B 质量跌落时默认软件受控停止并锁存，不自动回阶段 A。
    motion::Result refreshQuality(motion::TimeNs now,
                                  motion::MetresPerSecond vL,
                                  motion::MetresPerSecond vR,
                                  bool velocityProvided,
                                  bool protectiveClear);

    // 由向内为正的应用坐标更新 s、b。传感器位移不能未经确认直接当作 q。
    void setApplicationPositions(motion::Metres qL, motion::Metres qR, bool valid);

    motion::StiffnessFacadeStatus facadeStatus() const noexcept { return m_facade.status(); }
    CoordinateStatus coordinates() const noexcept { return m_coord; }
    const SensorCache &sensors() const noexcept { return m_sensors; }
    const motion::StiffnessFacadeRequest &request() const noexcept { return m_req; }
    bool haveRequest() const noexcept { return m_haveReq; }
    motion::CommandId lastCommandId() const noexcept { return m_lastId; }
    bool phaseBImbalanceLatched() const noexcept { return m_phaseBImbalanceLatched; }

    // 测试用：把已提交命令在截止点消化进命令表。不是实时周期，也不构成 1 ms 承诺。
    motion::Result ingestSubmitted(motion::CycleId cycle) noexcept { return m_service.ingestAtDeadline(cycle); }

    // 用两个有效同源位移样本差分速度。dt<=0 或任一侧无效则返回 false。
    static bool differenceVelocity(const motion::DisplacementSample &prev,
                                   const motion::DisplacementSample &cur,
                                   motion::MetresPerSecond *out) noexcept;

    bool takePrevDisplacement(int side, motion::DisplacementSample *prev) const noexcept;

private:
    motion::CommandId nextId() noexcept;
    motion::Result submitType(motion::CommandType type, motion::CommandId id) noexcept;
    void stampSampleAge(motion::TimeNs receive, motion::TimeNs now, motion::DurationNs *age) const noexcept;

    motion::MotionService m_service;
    motion::MotionClient m_client;
    motion::StiffnessFacade m_facade;
    std::uint64_t m_nextCommand = 1;
    motion::CommandId m_lastId{};
    motion::StiffnessFacadeRequest m_req{};
    bool m_haveReq = false;
    SensorCache m_sensors{};
    CoordinateStatus m_coord{};
    motion::DisplacementSample m_prevDisp[2]{};
    bool m_havePrevDisp[2]{};
    motion::TimeNs m_windowStart{};
    bool m_windowRunning = false;
    bool m_phaseBImbalanceLatched = false;
};

}  // namespace stiffness

#endif  // STIFFNESS_MOTION_BRIDGE_H
