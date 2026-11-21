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

bool MotionService::takeReceipt(CommandReceipt *receipt) noexcept
{
    if (!receipt || !m_receiptCount) return false;
    *receipt = m_receipts[m_receiptHead];
    m_receiptHead = (m_receiptHead + 1) % m_receipts.size();
    --m_receiptCount;
    return true;
}

Result MotionService::rotateTerminalSession() noexcept
{
    if (!m_commands.empty() || m_receiptCount || !m_table.allTerminal())
        return Result::err(Status::Rejected, "Session rotation requires empty queue, acknowledged receipts and terminal commands");
    if (m_epoch.value == UINT64_MAX)
        return Result::err(Status::Rejected, "Session epoch exhausted");
    m_table = CommandTable{};
    bumpEpoch();
    return Result::ok();
}

Result MotionService::ingestAtDeadline(CycleId cycle) noexcept
{
    if (m_protective.isRaised()) m_safety.latchProtectiveStop(m_protective.reason());
    m_table.expireAt(cycle); // 回执背压也不能阻止过期命令失效。
    CommandEnvelope batch[kMaxCommandsPerCycle];
    std::size_t slots[kMaxCommandsPerCycle];
    const auto n = m_commands.peekReady(cycle, batch, slots, kMaxCommandsPerCycle);
    if (!n) return Result::ok();
    // 回执没空间就完全不消费，不能先弹队列再丢失拒绝原因。
    if (m_receipts.size() - m_receiptCount < n)
        return Result::err(Status::QueueFull, "Ingress receipts full; ready commands retained in queue");
    CommandReceipt outcomes[kMaxCommandsPerCycle];
    Result firstFailure = Result::ok();
    // 普通就绪批在副本预演；任一接收失败整批不进入表。
    // 接口要求同一串行owner，不声称这是跨线程共享内存/锁自由传输。
    CommandTable staged = m_table;
    for (std::uint8_t i = 0; i < n; ++i) {
        const auto &cmd = batch[i];
        outcomes[i].commandId = cmd.commandId; outcomes[i].sessionEpoch = cmd.sessionEpoch;
        if (cmd.type == CommandType::Cancel || cmd.type == CommandType::ProtectiveStop) continue;
        outcomes[i].result = staged.receive(cmd, cycle, m_config, m_epoch);
        outcomes[i].state = CommandState::Received;
        if (!outcomes[i].result.isOk() && firstFailure.isOk()) firstFailure = outcomes[i].result;
    }
    if (firstFailure.isOk()) m_table = staged;
    else {
        for (std::uint8_t i = 0; i < n; ++i) {
            if (batch[i].type == CommandType::Cancel || batch[i].type == CommandType::ProtectiveStop) continue;
            if (outcomes[i].result.isOk())
                outcomes[i].result = Result::err(Status::Rejected, "Atomic ready batch rejected; another member failed admission");
            outcomes[i].state = CommandState::Rejected;
        }
    }
    // 即使普通批因满表拒绝，也执行本批控制命令；同批新命令先接收再取消，不能抢跑漏取消。
    for (std::uint8_t i = 0; i < n; ++i) {
        const auto &cmd = batch[i];
        if (cmd.type != CommandType::Cancel && cmd.type != CommandType::ProtectiveStop) continue;
        auto &receipt = outcomes[i];
        if (cmd.protocolVersion != kCommandProtocolVersion) {
            receipt.result = Result::err(Status::Rejected, "Unsupported control protocol");
        } else if (cmd.expiresAtCycle.value && !(cycle < cmd.expiresAtCycle)) {
            receipt.result = Result::err(Status::Expired, "Expired control command");
        } else if (!(cmd.sessionEpoch == m_epoch) || !(cmd.configGeneration == m_config)) {
            receipt.result = Result::err(Status::Rejected, "Stale control session/configuration");
        } else if (cmd.type == CommandType::ProtectiveStop) {
            m_protective.raise("protective stop command", cmd.commandId);
            m_safety.latchProtectiveStop("protective stop command");
            receipt.result = Result::ok(); receipt.state = CommandState::Accepted;
        } else {
            CommandState state;
            if (!m_table.find(cmd.commandId, &state, nullptr))
                receipt.result = Result::err(Status::Rejected, "Cancellation target unknown");
            else {
                const auto next = state == CommandState::Received ? CommandState::Rejected
                    : state == CommandState::Accepted ? CommandState::Cancelled : CommandState::Stopping;
                if (state != CommandState::Received && state != CommandState::Accepted && state != CommandState::Active)
                    receipt.result = Result::err(Status::Rejected, "Cancellation target already terminal or stopping");
                else receipt.result = m_table.transition(cmd.commandId, next, cycle, Status::Ok, "cancel confirmed");
                m_table.find(cmd.commandId, &receipt.state, nullptr);
            }
        }
        if (!receipt.result.isOk() && firstFailure.isOk()) firstFailure = receipt.result;
    }
    for (std::uint8_t i = 0; i < n; ++i) {
        m_receipts[(m_receiptHead + m_receiptCount) % m_receipts.size()] = outcomes[i];
        ++m_receiptCount;
    }
    m_commands.consumeSlots(slots, n);
    m_table.expireAt(cycle);
    return firstFailure;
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
