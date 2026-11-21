#ifndef MOTION_MOTION_SERVICE_H
#define MOTION_MOTION_SERVICE_H

// 进程内 MotionService：命令路由与快照发布。不是 UI 可直接调用的周期对象。

#include "motion/client.h"
#include "motion/csp.h"
#include "motion/ipc.h"
#include "motion/runtime.h"
#include "motion/safety.h"

namespace motion {

// 队列接收不等于命令表接收；每个已消费信封都有不覆盖的有界回执。
struct CommandReceipt {
    CommandId commandId;
    SessionEpoch sessionEpoch;
    Result result;
    CommandState state = CommandState::Rejected;
};

class MotionService {
public:
    MotionService() noexcept;

    CommandQueue &commands() noexcept { return m_commands; }
    ProtectiveStopLatch &protective() noexcept { return m_protective; }
    SnapshotSeqLock &snapshots() noexcept { return m_snapshots; }
    CommandTable &table() noexcept { return m_table; }
    SafetySupervisor &safety() noexcept { return m_safety; }

    SessionEpoch epoch() const noexcept { return m_epoch; }
    ConfigGeneration configGeneration() const noexcept { return m_config; }

    void setConfigGeneration(ConfigGeneration g) noexcept { m_config = g; }
    void bumpEpoch() noexcept;  // 会话重建，撤销旧租约，目标不得自动追赶

    MotionClient makeClient() noexcept;

    // 在命令读取截止点调用：消化队列、处理保护停止、作废超期命令。
    Result ingestAtDeadline(CycleId cycle) noexcept;
    bool takeReceipt(CommandReceipt *receipt) noexcept;
    std::size_t pendingReceipts() const noexcept { return m_receiptCount; }
    // 仅空队列、回执已确认、全部命令终态时清空有限表并切换epoch；旧client必须失效。
    Result rotateTerminalSession() noexcept;

private:
    CommandQueue m_commands;
    ProtectiveStopLatch m_protective;
    SnapshotSeqLock m_snapshots;
    CommandTable m_table;
    SafetySupervisor m_safety;
    std::array<CommandReceipt, kCommandTableCapacity> m_receipts{};
    std::size_t m_receiptHead = 0, m_receiptCount = 0;
    SessionEpoch m_epoch{1};
    ConfigGeneration m_config{1};
};

}  // namespace motion

#endif  // MOTION_MOTION_SERVICE_H
