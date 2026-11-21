#include "motion/motion_service.h"

namespace motion {

MotionService::MotionService() noexcept = default;

void MotionService::bumpEpoch() noexcept
{
    m_epoch = SessionEpoch{m_epoch.value + 1};
    // 旧会话命令在后续 receive 时因 epoch 不匹配被拒绝；不自动追赶目标。
}

MotionClient MotionService::makeClient() noexcept
{
    return MotionClient(&m_commands, &m_protective, &m_snapshots, m_epoch, m_config);
}

void MotionService::ingestAtDeadline(CycleId cycle) noexcept
{
    if (m_protective.isRaised())
        m_safety.latchProtectiveStop(m_protective.reason());

    CommandEnvelope batch[kMaxCommandsPerCycle];
    const std::uint8_t n = m_commands.popReady(cycle, batch, kMaxCommandsPerCycle);
    for (std::uint8_t i = 0; i < n; ++i) {
        const CommandEnvelope &cmd = batch[i];
        if (cmd.type == CommandType::ProtectiveStop) {
            m_protective.raise("protective stop command", cmd.commandId);
            m_safety.latchProtectiveStop("protective stop command");
            continue;
        }
        if (cmd.type == CommandType::Cancel) {
            // commandId 指向被取消的命令，不作为新行入库。
            // Received 按状态表只能到 Rejected；Accepted/Active 按表进入 Cancelled 或 Stopping。
            CommandState st;
            if (!m_table.find(cmd.commandId, &st, nullptr))
                continue;
            if (st == CommandState::Received)
                m_table.transition(cmd.commandId, CommandState::Rejected, cycle, Status::Ok,
                                   "cancelled before accept");
            else if (st == CommandState::Accepted)
                m_table.transition(cmd.commandId, CommandState::Cancelled, cycle, Status::Ok,
                                   "cancelled before active");
            else if (st == CommandState::Active)
                m_table.transition(cmd.commandId, CommandState::Stopping, cycle, Status::Ok,
                                   "cancel of active motion enters stop procedure");
            continue;
        }
        m_table.receive(cmd, cycle, m_config, m_epoch);
    }
    m_table.expireAt(cycle);
}

MotionClient::MotionClient(CommandQueue *commands,
                           ProtectiveStopLatch *protective,
                           SnapshotSeqLock *snapshots,
                           SessionEpoch epoch,
                           ConfigGeneration config) noexcept
    : m_commands(commands), m_protective(protective), m_snapshots(snapshots),
      m_epoch(epoch), m_config(config)
{
}

Result MotionClient::submit(const CommandEnvelope &cmd) noexcept
{
    if (!m_commands)
        return Result::err(Status::Faulted, "client not bound");
    CommandEnvelope copy = cmd;
    copy.sessionEpoch = m_epoch;
    copy.configGeneration = m_config;
    if (copy.protocolVersion == 0)
        copy.protocolVersion = kCommandProtocolVersion;
    return m_commands->push(copy);
}

Result MotionClient::cancel(CommandId id, CycleId validFrom) noexcept
{
    CommandEnvelope cmd;
    cmd.protocolVersion = kCommandProtocolVersion;
    cmd.sessionEpoch = m_epoch;
    cmd.configGeneration = m_config;
    cmd.commandId = id;
    cmd.validFromCycle = validFrom;
    cmd.type = CommandType::Cancel;
    return submit(cmd);
}

Result MotionClient::protectiveStop(const char *reason, CommandId related) noexcept
{
    if (!m_protective)
        return Result::err(Status::Faulted, "client not bound");
    m_protective->raise(reason, related);
    return Result::ok();
}

Result MotionClient::readSnapshot(MotionSnapshot *out) noexcept
{
    if (!m_snapshots || !out)
        return Result::err(Status::InvalidArgument, "missing snapshot pointer or channel");
    const Result r = m_snapshots->read(out);
    if (!r.isOk())
        out->valid = false;
    return r;
}

}  // namespace motion
