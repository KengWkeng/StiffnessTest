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
