#include "OfflineMotionBackend.h"
#include "ConfiguredMotionPlanning.h"
#include <QCryptographicHash>
#include <QJsonDocument>
#include <cmath>

QByteArray OfflineMotionBackend::fingerprint(const HardwareInventory &inventory)
{
    return QCryptographicHash::hash(QJsonDocument(inventory.document).toJson(QJsonDocument::Compact),
                                    QCryptographicHash::Sha256).toHex();
}

void OfflineMotionBackend::selectMode(OfflineMotionMode mode)
{
    cancel();
    m_starts.clear();
    m_startConfiguration.clear();
    m_mode = mode;
}
bool OfflineMotionBackend::isSimulation() const { return m_mode == OfflineMotionMode::ExplicitSimulation; }

bool OfflineMotionBackend::setStarts(const HardwareInventory &inventory, const QMap<int, double> &startsMm)
{
    m_starts.clear();
    m_startConfiguration.clear();
    if (!isSimulation() || startsMm.isEmpty()) return false;
    HardwareInventory checked;
    QString error;
    if (!HardwareInventory::parse(inventory.document, checked, error)) return false;
    const int axisCount = checked.document.value("axes").toArray().size();
    for (auto i = startsMm.begin(); i != startsMm.end(); ++i)
        if (i.key() < 0 || i.key() >= axisCount || !std::isfinite(i.value())) return false;
    m_starts = startsMm;
    m_startConfiguration = fingerprint(checked);
    return true;
}

OfflineMotionResult OfflineMotionBackend::reject(const char *reason) const
{
    OfflineMotionResult r;
    r.source = isSimulation() ? QStringLiteral("TEST_SIMULATION") : QStringLiteral("DISABLED");
    r.result = motion::Result::err(motion::Status::InvalidArgument, reason);
    return r;
}

OfflineMotionResult OfflineMotionBackend::submit(const HardwareInventory &inventory,
                                                 const QVector<int> &axes, double targetMm)
{
    // 先校验整组轨迹，再提交单一命令票据；任一轴失败不得留下半组提交。
    if (!isSimulation()) return reject("Explicit simulation selection required");
    if (m_current.commandId.value && !motion::isTerminal(m_current.state))
        return reject("Cancel or complete the pending simulated command first");
    // 仅模式/在途拒绝保留下一次显式起点；其余验证/容量尝试统一消费，失败后必须重新提供。
    const auto starts = m_starts;
    const auto configured = m_startConfiguration;
    m_starts.clear(); m_startConfiguration.clear();
    if (axes.isEmpty() || axes.size() > 2 || !std::isfinite(targetMm))
        return reject("Invalid business target or axis group");
    if (configured != fingerprint(inventory)) return reject("Explicit simulated start missing or configuration changed");
    OfflineMotionResult candidate;
    candidate.source = QStringLiteral("TEST_SIMULATION");
    candidate.configurationSha256 = configured;
    const auto bindings = inventory.document.value("axes").toArray();
    QSet<int> seen;
    for (int axis : axes) {
        if (axis < 0 || axis >= bindings.size() || seen.contains(axis) || !starts.contains(axis))
            return reject("Explicit start required for every distinct application axis");
        seen.insert(axis);
        const auto plan = ConfiguredMotionPlanning::prepareMillimetres(inventory,
            bindings[axis].toObject().value("id").toString(), starts.value(axis), targetMm);
        if (!plan.result.isOk()) {
            candidate.result = plan.result;
            return candidate;
        }
        candidate.trajectories.append(plan.segment);
    }
    if (!m_bridge.service().table().freeSlots()) {
        auto full = reject("Command table full; explicitly rotate terminal simulation session");
        full.result.status = motion::Status::QueueFull;
        return full;
    }
    motion::CommandEnvelope envelope;
    envelope.commandId = motion::CommandId{m_nextId++};
    envelope.type = candidate.trajectories.first().kind == motion::PlannerKind::SCurve
        ? motion::CommandType::SCurveMove : motion::CommandType::TrapezoidMove;
    envelope.validFromCycle = motion::CycleId{++m_cycle};
    // 票据不伪装成真实周期协议载荷：轨迹保存在本离线适配器，不传指针或设备目标。
    candidate.result = m_bridge.client().submit(envelope);
    if (!candidate.result.isOk()) return candidate;
    candidate.commandId = envelope.commandId;
    candidate.sessionEpoch = m_bridge.service().epoch();
    candidate.result = acknowledge(envelope.commandId, envelope.validFromCycle);
    if (!candidate.result.isOk()) return candidate;
    candidate.result = m_bridge.service().table().transition(envelope.commandId, motion::CommandState::Accepted,
        envelope.validFromCycle, motion::Status::Ok, "TEST_SIMULATION accepted; not a device command");
    candidate.commandId = envelope.commandId;
    m_bridge.service().table().find(envelope.commandId, &candidate.state, nullptr);
    m_current = candidate;
    return candidate;
}

motion::Result OfflineMotionBackend::acknowledge(motion::CommandId id, motion::CycleId cycle)
{
    const auto ingress = m_bridge.service().ingestAtDeadline(cycle);
    motion::CommandReceipt receipt;
    while (m_bridge.service().takeReceipt(&receipt)) {
        if (receipt.commandId == id && receipt.sessionEpoch == m_bridge.service().epoch())
            return receipt.result;
    }
    return ingress.isOk() ? motion::Result::err(motion::Status::Rejected, "Core admission receipt missing") : ingress;
}

motion::Result OfflineMotionBackend::rotateSimulationSession()
{
    if (!isSimulation()) return motion::Result::err(motion::Status::Rejected, "Explicit simulation required");
    const auto result = m_bridge.service().rotateTerminalSession();
    if (result.isOk()) {
        m_bridge.client() = m_bridge.service().makeClient();
        m_starts.clear(); m_startConfiguration.clear();
    }
    return result;
}

OfflineMotionResult OfflineMotionBackend::completeSimulation(const HardwareInventory &inventory)
{
    auto &table = m_bridge.service().table();
    if (!isSimulation() || !m_current.commandId.value ||
        !table.find(m_current.commandId, &m_current.state, nullptr) ||
        (m_current.state != motion::CommandState::Accepted && m_current.state != motion::CommandState::Active &&
         m_current.state != motion::CommandState::Stopping))
        return reject("No accepted simulated command");
    // 已确认Stopping只做停止票据收尾，不再按新配置继续原目标，也不要求恢复旧配置。
    if (m_current.state != motion::CommandState::Stopping &&
        fingerprint(inventory) != m_current.configurationSha256) {
        auto cancelled = cancel();
        // 配置拒绝不能遮盖实际取消/核心转换错误；失败保留真实状态和原因供重试。
        if (cancelled.result.isOk())
            cancelled.result = motion::Result::err(motion::Status::InvalidArgument,
                                                   "Configuration changed; simulated cancellation requested");
        return cancelled;
    }
    m_current.simulatedEndpointsMm.clear();
    if (m_current.state == motion::CommandState::Accepted) {
        m_current.result = table.transition(m_current.commandId, motion::CommandState::Active,
            motion::CycleId{++m_cycle}, motion::Status::Ok, "TEST_SIMULATION explicit mathematical activation");
        table.find(m_current.commandId, &m_current.state, nullptr);
        if (!m_current.result.isOk()) return m_current;
    }
    const bool stopping = m_current.state == motion::CommandState::Stopping;
    m_current.result = table.transition(m_current.commandId, motion::CommandState::Completed,
        motion::CycleId{++m_cycle}, motion::Status::Ok,
        stopping ? "TEST_SIMULATION stop finalized; original target not completed"
                 : "TEST_SIMULATION explicit mathematical completion");
    table.find(m_current.commandId, &m_current.state, nullptr); // 不凭本地意图写Completed。
    if (m_current.result.isOk() && !stopping) {
        for (const auto &trajectory : m_current.trajectories) {
            const auto point = motion::sampleTrajectory(trajectory, trajectory.duration);
            m_current.simulatedEndpointsMm.append(point.q.v * 1000.0);
        }
    }
    return m_current;
}

OfflineMotionResult OfflineMotionBackend::cancel()
{
    m_starts.clear(); m_startConfiguration.clear();
    auto &table = m_bridge.service().table();
    if (!m_current.commandId.value || !table.find(m_current.commandId, &m_current.state, nullptr) ||
        motion::isTerminal(m_current.state) || m_current.state == motion::CommandState::Stopping)
        return reject("No cancellable simulated command");
    m_current.result = m_bridge.client().cancel(m_current.commandId, motion::CycleId{++m_cycle});
    if (!m_current.result.isOk()) return m_current;
    m_current.result = acknowledge(m_current.commandId, motion::CycleId{m_cycle});
    table.find(m_current.commandId, &m_current.state, nullptr);
    m_current.simulatedEndpointsMm.clear();
    return m_current;
}


// 以下仅是已审SimulatedRuntime的应用装配，不改核心算法/协议。
// feedback固定在本次显式合成起点，仅刷新独立序号和虚拟单调时刻；apply绝不回显fb。
#include "motion/simulated_runtime.h"
#include <cmath>
struct OfflineMotionBackend::TickPlayback {
    struct Axis final : motion::IAxis {
        motion::DriveProfile prof{}; motion::Kinematics kin{};
        motion::AxisFeedback fb{}; motion::AxisCommandState cmd{};
        motion::AxisId id() const noexcept override { return fb.axis; }
        const motion::DriveProfile &profile() const noexcept override { return prof; }
        const motion::Kinematics &kinematics() const noexcept override { return kin; }
        motion::AxisFeedback feedback() const noexcept override { return fb; }
        motion::AxisCommandState commandState() const noexcept override { return cmd; }
        motion::Result applyPositionCommand(const motion::CycleContext &, motion::Metres q,
                motion::MetresPerSecond v, motion::MetresPerSecond2 a) noexcept override {
            cmd.axis=id(); cmd.qCmd=q; cmd.vCmd=v; cmd.aCmd=a; cmd.valid=true;
            return motion::Result::ok(); // 仅虚拟输出成功，不写真实设备、不更新反馈。
        }
        void latchFault(const char *) noexcept override {}
    };
    struct Job {
        Axis axis; motion::TrajectoryPlayer player; motion::SimulatedRuntime runtime;
        explicit Job(int ms) : runtime(motion::DurationNs::from_ms(ms), motion::DurationNs::from_ms(ms*2)) {}
    };
    motion::MotionService service;
    std::unique_ptr<Job> job;
    QByteArray hash;
    int axisIndex=0, periodMs=10, ageMs=30, graceMs=250;
    double positionMm=0;
    bool running=false, cancelled=false, needsReset=false;
    quint64 nextId=1;
    OfflineMotionResult current;
};
OfflineMotionBackend::OfflineMotionBackend() = default;
OfflineMotionBackend::~OfflineMotionBackend() = default;
void OfflineMotionBackend::closePlayback() { m_playback.reset(); }
bool OfflineMotionBackend::playbackEnabled() const { return bool(m_playback); }
bool OfflineMotionBackend::playbackBusy() const { return m_playback && m_playback->running; }
int OfflineMotionBackend::playbackPeriodMs() const { return m_playback ? m_playback->periodMs : 10; }
double OfflineMotionBackend::playbackPositionMm() const { return m_playback ? m_playback->positionMm : 0; }
bool OfflineMotionBackend::openPlayback(const HardwareInventory &inventory, QString &error) {
    if (playbackBusy()) { error="模拟运行中，先停止并等待逻辑终态"; return false; }
    const auto p=inventory.document.value("offlineSimulation").toObject();
    auto fail=[&](const QString &s){error=s; return false;};
    if (p.value("enabled")!=QJsonValue(true) || p.value("source")!=QJsonValue("TEST_SIMULATION") ||
        p.value("syntheticAssumptions")!=QJsonValue(true))
        return fail("仅显式TEST_SIMULATION配置可启动；无连接失败fallback");
    auto integer=[&](const char *k,int lo,int hi){const auto v=p.value(k);return v.isDouble() && std::isfinite(v.toDouble()) && v.toDouble()==v.toInt(-999) && v.toInt()>=lo && v.toInt()<=hi;};
    if (!integer("axisIndex",0,0) || !integer("periodMs",1,50) || !integer("feedbackMaxAgeMs",1,1000) ||
        !integer("terminalGraceMs",50,1000) || !hardware_config::finiteNumber(p.value("initialPositionMm")))
        return fail("模拟仅支持轴0，且需显式有限起点、虚拟拍/年龄/收尾策略");
    const auto axes=inventory.document.value("axes").toArray();
    if (axes.isEmpty()) return fail("缺少模拟轴配置");
    const auto q=p.value("initialPositionMm").toDouble();
    auto check=ConfiguredMotionPlanning::prepareMillimetres(inventory,axes[0].toObject().value("id").toString(),q,q);
    if (!check.result.isOk()) return fail(QString::fromLatin1(check.result.reason));
    auto playback=std::make_unique<TickPlayback>();
    playback->hash=fingerprint(inventory); playback->positionMm=q;
    playback->periodMs=p.value("periodMs").toInt(); playback->ageMs=p.value("feedbackMaxAgeMs").toInt();
    playback->graceMs=p.value("terminalGraceMs").toInt();
    m_playback=std::move(playback); error.clear(); return true;
}
OfflineMotionResult OfflineMotionBackend::startPlayback(const HardwareInventory &inventory,int axis,double target) {
    if (!m_playback) return reject("Explicit tick simulation profile not selected");
    auto &p=*m_playback;
    auto rejectJob=[&](const char *reason){OfflineMotionResult r;r.configurationSha256=p.hash;r.source="TEST_SIMULATION";r.result=motion::Result::err(motion::Status::InvalidArgument,reason);return r;};
    if (p.needsReset) return rejectJob("Cancelled/faulted reference requires explicit profile reconnect; no inferred standstill");
    if (p.running) return rejectJob("Simulation busy; stop or wait for terminal ticket");
    if (axis!=p.axisIndex) return rejectJob("TEST_SIMULATION supports single axis 0 only; no dual-axis execution");
    if (p.hash!=fingerprint(inventory)) return rejectJob("Simulation profile changed; explicitly reconnect profile");
    auto a=inventory.document.value("axes").toArray()[axis].toObject();
    auto plan=ConfiguredMotionPlanning::prepareMillimetres(inventory,a.value("id").toString(),p.positionMm,target);
    if (!plan.result.isOk()) return rejectJob(plan.result.reason);
    // 每次新按钮命令建立新虚拟时钟epoch；仅在旧票据全部终态且回执排空后轮换。
    if (p.job || p.service.table().freeSlots()==0) {
        auto r=p.service.rotateTerminalSession(); if (!r.isOk()) return rejectJob(r.reason);
    }
    auto job=std::make_unique<TickPlayback::Job>(p.periodMs);
    auto &ax=job->axis;
    ax.prof.capabilities.csp=true;ax.prof.capabilities.hasPositionActual=true;
    ax.fb.axis=plan.segment.axis;ax.fb.q=plan.segment.start.q;
    ax.fb.positionValid=ax.fb.velocityValid=ax.fb.busValid=true;
    ax.fb.operational=ax.fb.enabled402=true;ax.fb.velocitySource=motion::VelocitySource::DriveObject;
    ax.kin.countsPerMetre=a.value("countsPerMm").toDouble()*1000;
    ax.kin.direction=a.value("inwardSign").toInt();
    ax.kin.zeroOffset=motion::Metres{-a.value("originCounts").toDouble()/(ax.kin.direction*ax.kin.countsPerMetre)};
    plan.segment.configGeneration=p.service.configGeneration();
    auto r=job->player.load(plan.segment); if(!r.isOk()) return rejectJob(r.reason);
    job->runtime.attachService(&p.service);job->runtime.attachAxis(&ax);job->runtime.attachPlayer(&job->player);
    motion::GroupLimits limits{};limits.count=1;const auto l=plan.segment.limitsUsed;
    limits.axes[0]={ax.id(),l.qMin,l.qMax,l.vmax,l.amax,true};job->runtime.setGroupLimits(limits);
    r=job->runtime.setFeedbackMaxAge(motion::DurationNs::from_ms(p.ageMs));if(!r.isOk())return rejectJob(r.reason);
    motion::CommandEnvelope e{};e.commandId=motion::CommandId{p.nextId++};e.sessionEpoch=p.service.epoch();
    e.configGeneration=p.service.configGeneration();e.type=plan.segment.kind==motion::PlannerKind::SCurve ? motion::CommandType::SCurveMove : motion::CommandType::TrapezoidMove;
    e.validFromCycle=motion::CycleId{1};
    e.expiresAtCycle=motion::CycleId{static_cast<quint64>((plan.segment.duration.ns+999999)/1000000/p.periodMs)+static_cast<quint64>(p.graceMs/p.periodMs)+10};
    motion::InitialCommandState initial{};initial.command=e.commandId;initial.generation=motion::Generation{1};
    initial.q.count=initial.v.count=1;initial.q.axisSlots[0]={ax.id(),plan.segment.start.q,true};
    initial.v.axisSlots[0]={ax.id(),motion::MetresPerSecond{0},true};
    r=job->runtime.submitPrepared(e,initial);if(!r.isOk())return rejectJob(r.reason);
    p.current={};p.current.source="TEST_SIMULATION";p.current.configurationSha256=p.hash;
    p.current.commandId=e.commandId;p.current.sessionEpoch=e.sessionEpoch;p.current.result=r;
    p.current.state=motion::CommandState::Received;p.current.trajectories={plan.segment};
    p.job=std::move(job);p.running=true;p.cancelled=false;
    return p.current;
}
OfflineMotionResult OfflineMotionBackend::tickPlayback(const HardwareInventory &inventory) {
    if(!m_playback || !m_playback->running) return reject("No active tick simulation");
    auto &p=*m_playback;auto &j=*p.job;
    if(p.hash!=fingerprint(inventory) && !p.cancelled) { auto r=j.runtime.cancelPrepared(); if(r.isOk())p.cancelled=true; }
    j.axis.fb.seq=j.runtime.lastCycle().id.value+1;
    j.axis.fb.sampleTime=motion::TimeNs{j.runtime.lastCycle().nominal.ns+motion::DurationNs::from_ms(p.periodMs).ns};
    j.runtime.cycleOnce(); // 只推进一个虚拟拍，不按墙钟追赶，也不根据定时器直接到终点。
    motion::CommandReceipt receipt;while(j.runtime.takeReceipt(&receipt)) { if(!receipt.result.isOk())p.current.result=receipt.result; }
    const auto &tick=j.runtime.lastTick();
    if(tick.commandStateValid)p.current.state=tick.commandState;
    if(j.axis.cmd.valid)p.positionMm=j.axis.cmd.qCmd.v*1000;
    p.current.result=tick.result;
    if(tick.result.status==motion::Status::NotActive && !tick.outputAttempted)p.current.result=motion::Result::ok();
    if(p.current.state==motion::CommandState::Completed) {
        p.running=false;p.current.simulatedEndpointsMm={p.positionMm};
    } else if(p.current.state==motion::CommandState::Faulted || p.current.state==motion::CommandState::Rejected || p.current.state==motion::CommandState::Cancelled) {
        p.running=false;p.needsReset=true; // 取消只冻结参考，靠显式期限收为Faulted；不假报停稳或Completed。
    }
    p.current.hardwareFeedbackValid=false;return p.current;
}
OfflineMotionResult OfflineMotionBackend::stopPlayback() {
    if(!m_playback || !m_playback->running)return reject("No active tick simulation to freeze");
    auto &p=*m_playback;auto r=p.job->runtime.cancelPrepared();
    if(r.isOk())p.cancelled=true;
    auto out=p.current;out.result=r;out.source="TEST_SIMULATION";return out;
}
