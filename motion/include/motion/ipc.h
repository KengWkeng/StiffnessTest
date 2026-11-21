#ifndef MOTION_IPC_H
#define MOTION_IPC_H

// 进程内固定容量命令/事件通道。共享内存只是后续传输实现，不把 C++ 对象布局当协议。
// 序号锁读取必须限制重试；失败后按数据年龄作废该快照，视为本拍无有效新目标。
// 超期命令不得继续作为目标沿用；不能因读锁失败就把上一次成功读到的旧命令再交给轨迹生成器。

#include "motion/command.h"
#include "motion/reference.h"
#include "motion/result.h"
#include "motion/types.h"

#include <array>
#include <atomic>
#include <cstdint>

namespace motion {

struct CommandSlot {
    CommandEnvelope envelope;
    bool occupied = false;
    bool consumed = false;
};

// 单写者命令队列。满则拒绝，不静默丢开始/停止/复位。
class CommandQueue {
public:
    Result push(const CommandEnvelope &cmd) noexcept;
    // 取出最多 max 条尚未消费且已到 validFrom 的命令。max 必须 <= kMaxCommandsPerCycle。
    std::uint8_t popReady(CycleId cycle, CommandEnvelope *out, std::uint8_t max) noexcept;
    std::size_t size() const noexcept { return m_count; }
    bool empty() const noexcept { return m_count == 0; }

private:
    friend class MotionService;
    // 只预览不消费，保留原槽位扫描顺序；仅由同一串行owner提交有效槽位消费。
    std::uint8_t peekReady(CycleId cycle, CommandEnvelope *out, std::size_t *slots, std::uint8_t max) const noexcept;
    void consumeSlots(const std::size_t *slots, std::uint8_t count) noexcept;
    std::array<CommandSlot, kCommandTableCapacity> m_slots{};
    std::size_t m_count = 0;
};

// 保护停止独立锁存入口，不能被普通命令队列淹没。
class ProtectiveStopLatch {
public:
    void raise(const char *reason, CommandId related) noexcept;
    bool isRaised() const noexcept { return m_raised; }
    const char *reason() const noexcept { return m_reason; }
    CommandId related() const noexcept { return m_related; }
    void clear() noexcept;

private:
    bool m_raised = false;
    const char *m_reason = nullptr;
    CommandId m_related{};
};

// 固定容量快照，带序号锁。写者在 RT，读者在非 RT。
struct MotionSnapshot {
    std::uint64_t seq = 0;  // 奇数=正在写
    CycleId cycle;
    TimeNs stamp;
    DurationNs ageWhenCopied;  // 读者填写
    CommandId activeCommand;
    CommandState activeState = CommandState::Received;
    AxisPositions qCmd;
    AxisPositions qAct;
    AxisVelocities vCmd;
    bool valid = false;
};

class SnapshotSeqLock {
public:
    void publish(const MotionSnapshot &plain) noexcept;  // 由周期线程调用
    // 有界重试复制。失败返回 SeqLockInvalid，不得把旧成功快照当作本拍新目标。
    Result read(MotionSnapshot *out, int maxRetries = kSeqLockMaxRetries) const noexcept;
    void setInjectedFailCount(int n) noexcept { m_injectFails = n; }  // 测试钩子

private:
    mutable std::atomic<std::uint64_t> m_seq{0};
    MotionSnapshot m_data{};
    mutable int m_injectFails = 0;
};

// 命令表：跟踪生命周期、同一 commandId 有界去重、超期作废。
class CommandTable {
public:
    Result receive(const CommandEnvelope &cmd, CycleId now, ConfigGeneration cfg,
                   SessionEpoch epoch) noexcept;
    Result transition(CommandId id, CommandState to, CycleId now, Status reason,
                      const char *detail) noexcept;

    bool find(CommandId id, CommandState *state, const CommandEnvelope **env) const noexcept;
    void expireAt(CycleId now) noexcept;  // 将已到期且尚未终态的命令转入 Rejected 或 Faulted

    std::size_t freeSlots() const noexcept;
    bool allTerminal() const noexcept;
    void injectTransitionFailureForTest(CommandState state, int count = 1) noexcept
    { m_failState = state; m_failCount = count; }

    CommandId active() const noexcept { return m_active; }
    CommandState activeState() const noexcept { return m_activeState; }
    const CommandEnvelope *activeEnvelope() const noexcept;

    std::uint8_t drainEvents(CommandEvent *out, std::uint8_t max) noexcept;

private:
    struct Entry {
        bool used = false;
        CommandEnvelope envelope;
        CommandState state = CommandState::Received;
        Generation generation{};
        CycleId lastCycle{};
    };

    std::array<Entry, kCommandTableCapacity> m_entries{};
    std::array<CommandEvent, kEventQueueCapacity> m_events{};
    std::uint8_t m_eventHead = 0;
    std::uint8_t m_eventCount = 0;
    CommandId m_active{};
    CommandState m_activeState = CommandState::Received;
    const char *m_activeDetail = nullptr;

    CommandState m_failState = CommandState::Completed;
    int m_failCount = 0;
    Entry *findEntry(CommandId id) noexcept;
    const Entry *findEntry(CommandId id) const noexcept;
    Entry *allocEntry() noexcept;
    void pushEvent(CommandId id, Generation g, CommandState s, Status r,
                   CycleId cycle, const char *detail) noexcept;
};

}  // namespace motion

#endif  // MOTION_IPC_H
