#include "StiffnessMotionBridge.h"

#include <cmath>

namespace stiffness {

namespace {

bool timedOut(const motion::DurationNs &age, const motion::DurationNs &limit)
{
    return age.ns < 0 || age.ns >= limit.ns;
}

}  // namespace

StiffnessMotionBridge::StiffnessMotionBridge()
    : m_client(m_service.makeClient())
{
}

motion::CommandId StiffnessMotionBridge::nextId() noexcept
{
    motion::CommandId id{m_nextCommand++};
    m_lastId = id;
    return id;
}

motion::Result StiffnessMotionBridge::submitType(motion::CommandType type, motion::CommandId id) noexcept
{
    motion::CommandEnvelope env{};
    env.protocolVersion = motion::kCommandProtocolVersion;
    env.commandId = id;
    env.validFromCycle = motion::CycleId{0};
    // 过期周期由后续真实运行时确定；此处只保证在未接入主站前不会被立刻当作已过期。
    env.expiresAtCycle = motion::CycleId{0xffffffffffffffffULL};
    env.type = type;
    return m_client.submit(env);
}

motion::Result StiffnessMotionBridge::startBalance(const motion::StiffnessFacadeRequest &req)
{
    const motion::CommandId id = nextId();
    const motion::Result r = m_facade.startBalance(req, id);
    if (!r.isOk())
        return r;
    m_req = req;
    m_haveReq = true;
    m_windowRunning = false;
    m_windowStart = motion::TimeNs{};
    m_phaseBImbalanceLatched = false;
    const motion::Result submitted = submitType(motion::CommandType::StartBalance, id);
    if (!submitted.isOk())
        return submitted;
    return motion::Result::ok();
}

motion::Result StiffnessMotionBridge::startSynchronousLoading()
{
    const motion::CommandId id = nextId();
    const motion::Result r = m_facade.startSynchronousLoading(id);
    if (!r.isOk())
        return r;
    const motion::Result submitted = submitType(motion::CommandType::StartSynchronousLoading, id);
    if (!submitted.isOk())
        return submitted;
    return motion::Result::ok();
}

motion::Result StiffnessMotionBridge::requestSoftwareStop(motion::StopPolicy policy)
{
    const motion::Result r = m_facade.requestStop(policy);
    if (!r.isOk())
        return r;
    // 取消活动命令；这是软件停止，不是硬件 STO。
    return m_client.cancel(m_facade.status().activeCommand, motion::CycleId{0});
}

motion::Result StiffnessMotionBridge::protectiveStop(const char *reason)
{
    const char *text = reason ? reason : motion::kSoftwareStopIsNotSto;
    const motion::Result r = m_client.protectiveStop(text, m_lastId);
    if (!r.isOk())
        return r;
    // 保护锁存后同步把门面置为停止，避免界面仍显示加载中。
    (void)m_facade.requestStop(motion::StopPolicy::Hold);
    return motion::Result::ok();
}

void StiffnessMotionBridge::stampSampleAge(motion::TimeNs receive, motion::TimeNs now,
                                           motion::DurationNs *age) const noexcept
{
    if (!age)
        return;
    if (now.ns >= receive.ns)
        *age = now - receive;
    else
        *age = motion::DurationNs::from_ns(0);
}

void StiffnessMotionBridge::noteDisplacement(int side, double valueMm, std::int64_t receiveTimeMs,
                                             std::uint64_t seq, bool valid, motion::TimeNs now)
{
    if (side != 0 && side != 1)
        return;
    motion::DisplacementSample &s = m_sensors.disp[side];
    const bool repeat = (seq != 0 && seq == s.seq);
    if (m_havePrevDisp[side] && s.seq != seq)
        m_prevDisp[side] = s;
    else if (!m_havePrevDisp[side] && s.seq != 0)
        m_prevDisp[side] = s;
    if (s.seq != 0)
        m_havePrevDisp[side] = true;

    s.value = motion::Metres::from_mm(valueMm);
    s.sourceTime = motion::TimeNs::from_ns(0);  // 接口未提供源时钟，不伪造
    s.receiveTime = motion::TimeNs::from_ns(receiveTimeMs * 1000000);
    s.seq = seq;
    stampSampleAge(s.receiveTime, now, &s.age);
    if (!valid)
        s.quality = motion::SampleQuality::Invalid;
    else if (repeat)
        s.quality = motion::SampleQuality::HeldRepeat;
    else
        s.quality = motion::SampleQuality::Fresh;
    s.valid = valid;
}

void StiffnessMotionBridge::noteForce(int side, double valueN, std::int64_t receiveTimeMs,
                                      std::uint64_t seq, motion::TimeNs now)
{
    if (side != 0 && side != 1)
        return;
    motion::ForceSample &s = m_sensors.force[side];
    const bool repeat = (seq != 0 && seq == s.seq);
    s.value = motion::Newtons::from_n(valueN);
    s.sourceTime = motion::TimeNs::from_ns(0);
    s.receiveTime = motion::TimeNs::from_ns(receiveTimeMs * 1000000);
    s.seq = seq;
    stampSampleAge(s.receiveTime, now, &s.age);
    s.quality = repeat ? motion::SampleQuality::HeldRepeat : motion::SampleQuality::Fresh;
    s.valid = true;
}

bool StiffnessMotionBridge::differenceVelocity(const motion::DisplacementSample &prev,
                                               const motion::DisplacementSample &cur,
                                               motion::MetresPerSecond *out) noexcept
{
    if (!out)
        return false;
    if (!prev.valid || !cur.valid)
        return false;
    if (prev.quality == motion::SampleQuality::Invalid
        || cur.quality == motion::SampleQuality::Invalid)
        return false;
    if (cur.receiveTime.ns <= prev.receiveTime.ns)
        return false;
    if (cur.seq != 0 && prev.seq != 0 && cur.seq <= prev.seq)
        return false;
    const double dt = (cur.receiveTime - prev.receiveTime).seconds();
    if (!(dt > 0.0))
        return false;
    out->v = (cur.value.v - prev.value.v) / dt;
    return true;
}

bool StiffnessMotionBridge::takePrevDisplacement(int side, motion::DisplacementSample *prev) const noexcept
{
    if ((side != 0 && side != 1) || !prev)
        return false;
    if (!m_havePrevDisp[side])
        return false;
    *prev = m_prevDisp[side];
    return true;
}

void StiffnessMotionBridge::setApplicationPositions(motion::Metres qL, motion::Metres qR, bool valid)
{
    m_coord.qL = qL;
    m_coord.qR = qR;
    m_coord.s = motion::meanFeed(qL, qR);
    m_coord.b = motion::differential(qL, qR);
    m_coord.fromApplicationAxes = true;
    m_coord.valid = valid;
}

motion::Result StiffnessMotionBridge::refreshQuality(motion::TimeNs now,
                                                     motion::MetresPerSecond vL,
                                                     motion::MetresPerSecond vR,
                                                     bool velocityProvided,
                                                     bool protectiveClear)
{
    if (!m_haveReq)
        return motion::Result::err(motion::Status::NotActive, "startBalance was not called");
    if (!motion::balanceCriteriaComplete(m_req.criteria))
        return motion::Result::err(motion::Status::InvalidArgument,
                                   "balance criteria incomplete; application must provide thresholds");

    const motion::DurationNs timeout = m_req.criteria.sensorTimeout;
    for (int i = 0; i < 2; ++i)
        stampSampleAge(m_sensors.force[i].receiveTime, now, &m_sensors.force[i].age);

    auto forceOk = [&](const motion::ForceSample &s) {
        return s.valid && s.quality != motion::SampleQuality::Invalid && !timedOut(s.age, timeout);
    };

    // 刷新位移年龄（用于记录，不把传感器位移自动当作 q）。
    for (int i = 0; i < 2; ++i)
        stampSampleAge(m_sensors.disp[i].receiveTime, now, &m_sensors.disp[i].age);

    motion::BalanceQuality q{};
    q.leftForceValid = forceOk(m_sensors.force[0]);
    q.rightForceValid = forceOk(m_sensors.force[1]);
    // 软件不能创造真实同步采样；两侧均在超时内且有效则认为可配对，不另发明偏斜上限。
    q.pairable = q.leftForceValid && q.rightForceValid;
    const double fL = m_sensors.force[0].value.v;
    const double fR = m_sensors.force[1].value.v;
    q.contactEstablished = q.pairable
        && std::fabs(fL) >= m_req.criteria.contactThreshold.v
        && std::fabs(fR) >= m_req.criteria.contactThreshold.v;
    q.forceDifferenceOk = q.pairable
        && std::fabs(fL - fR) <= m_req.criteria.forceDifferenceMax.v;
    if (velocityProvided) {
        q.velocitySettled = std::fabs(vL.v) <= m_req.criteria.velocitySettleMax.v
            && std::fabs(vR.v) <= m_req.criteria.velocitySettleMax.v;
    } else {
        q.velocitySettled = false;
    }
    q.protectiveClear = protectiveClear;

    const bool readyForWindow = q.leftForceValid && q.rightForceValid && q.pairable
        && q.contactEstablished && q.forceDifferenceOk && q.velocitySettled && q.protectiveClear;
    if (readyForWindow) {
        if (!m_windowRunning) {
            m_windowStart = now;
            m_windowRunning = true;
        }
        const motion::DurationNs held = (now.ns >= m_windowStart.ns)
            ? (now - m_windowStart)
            : motion::DurationNs::from_ns(0);
        q.windowSatisfied = held.ns >= m_req.criteria.stableWindow.ns;
    } else {
        m_windowRunning = false;
        m_windowStart = motion::TimeNs{};
        q.windowSatisfied = false;
    }

    motion::PairedForceSnapshot snap{};
    snap.left = m_sensors.force[0];
    snap.right = m_sensors.force[1];
    if (q.pairable) {
        const std::int64_t skew = m_sensors.force[0].receiveTime.ns - m_sensors.force[1].receiveTime.ns;
        snap.skew = motion::DurationNs::from_ns(skew >= 0 ? skew : -skew);
    }
    snap.pairable = q.pairable;
    m_facade.writeForceSnapshot(snap);

    const motion::StiffnessPhase before = m_facade.status().phase;
    const motion::Result updated = m_facade.updateQuality(q);
    if (!updated.isOk())
        return updated;

    // 阶段 B 失衡：受控软件停止并锁存，不暗中回 A，也不自动再进 B。
    if (before == motion::StiffnessPhase::SynchronousLoading
        && m_facade.status().phase == motion::StiffnessPhase::SynchronousLoading
        && !m_facade.status().quality.qualified) {
        m_phaseBImbalanceLatched = true;
        return requestSoftwareStop(motion::StopPolicy::ControlledDecel);
    }
    return motion::Result::ok();
}

}  // namespace stiffness
