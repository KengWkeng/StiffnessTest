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
    const auto starts = m_starts;
    const auto configured = m_startConfiguration;
    m_starts.clear(); m_startConfiguration.clear();
    if (!isSimulation()) return reject("Explicit simulation selection required");
    if (m_current.state == motion::CommandState::Accepted)
        return reject("Cancel or complete the pending simulated command first");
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
    motion::CommandEnvelope envelope;
    envelope.commandId = motion::CommandId{m_nextId++};
    envelope.type = candidate.trajectories.first().kind == motion::PlannerKind::SCurve
        ? motion::CommandType::SCurveMove : motion::CommandType::TrapezoidMove;
    envelope.validFromCycle = motion::CycleId{++m_cycle};
    // 票据不伪装成真实周期协议载荷：轨迹保存在本离线适配器，不传指针或设备目标。
    candidate.result = m_bridge.client().submit(envelope);
    if (!candidate.result.isOk()) return candidate;
    m_bridge.ingestSubmitted(envelope.validFromCycle);
    candidate.result = m_bridge.service().table().transition(envelope.commandId, motion::CommandState::Accepted,
        envelope.validFromCycle, motion::Status::Ok, "TEST_SIMULATION accepted; not a device command");
    candidate.commandId = envelope.commandId;
    candidate.state = candidate.result.isOk() ? motion::CommandState::Accepted : motion::CommandState::Rejected;
    m_current = candidate;
    return candidate;
}

OfflineMotionResult OfflineMotionBackend::completeSimulation(const HardwareInventory &inventory)
{
    if (!isSimulation() || m_current.state != motion::CommandState::Accepted)
        return reject("No accepted simulated command");
    if (fingerprint(inventory) != m_current.configurationSha256) {
        auto cancelled = cancel();
        if (cancelled.state == motion::CommandState::Cancelled)
            cancelled.result = motion::Result::err(motion::Status::InvalidArgument,
                                                   "Configuration changed; simulated command cancelled");
        return cancelled;
    }
    auto &table = m_bridge.service().table();
    auto r = table.transition(m_current.commandId, motion::CommandState::Active, motion::CycleId{++m_cycle}, motion::Status::Ok, "TEST_SIMULATION explicit mathematical completion");
    if (!r.isOk()) { m_current.result = r; return m_current; }
    for (const auto &trajectory : m_current.trajectories) {
        const auto point = motion::sampleTrajectory(trajectory, trajectory.duration);
        m_current.simulatedEndpointsMm.append(point.q.v * 1000.0);
    }
    m_current.result = table.transition(m_current.commandId, motion::CommandState::Completed, motion::CycleId{++m_cycle}, motion::Status::Ok, "TEST_SIMULATION explicit mathematical completion");
    m_current.state = motion::CommandState::Completed;
    // 只是明确推进到数学片段终点；不写反馈缓存、不发targetReached、不触发自动试验或数据记录。
    return m_current;
}

OfflineMotionResult OfflineMotionBackend::cancel()
{
    m_starts.clear(); m_startConfiguration.clear();
    if (m_current.state != motion::CommandState::Accepted)
        return reject("No accepted simulated command to cancel");
    m_current.result = m_bridge.client().cancel(m_current.commandId, motion::CycleId{++m_cycle});
    if (!m_current.result.isOk()) return m_current;
    m_bridge.ingestSubmitted(motion::CycleId{m_cycle});
    motion::CommandState actual;
    if (!m_bridge.service().table().find(m_current.commandId, &actual, nullptr) ||
        actual != motion::CommandState::Cancelled) {
        m_current.result = motion::Result::err(motion::Status::Rejected, "Simulated cancellation not confirmed");
        return m_current;
    }
    m_current.state = actual;
    return m_current;
}
