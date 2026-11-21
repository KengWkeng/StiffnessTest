#include "motion/ipc.h"

#include <cstring>

namespace motion {

Result CommandQueue::push(const CommandEnvelope &cmd) noexcept
{
    if (m_count >= m_slots.size())
        return Result::err(Status::QueueFull, "command queue full; start/stop/reset not dropped silently");
    for (auto &s : m_slots) {
        if (!s.occupied) {
            s.envelope = cmd;
            s.occupied = true;
            s.consumed = false;
            ++m_count;
            return Result::ok();
        }
    }
    return Result::err(Status::QueueFull, "command queue full; start/stop/reset not dropped silently");
}

std::uint8_t CommandQueue::popReady(CycleId cycle, CommandEnvelope *out, std::uint8_t max) noexcept
{
    if (!out || max == 0)
        return 0;
    if (max > kMaxCommandsPerCycle)
        max = kMaxCommandsPerCycle;
    std::uint8_t n = 0;
    for (auto &s : m_slots) {
        if (n >= max)
            break;
        if (!s.occupied || s.consumed)
            continue;
        if (cycle < s.envelope.validFromCycle)
            continue;
        out[n++] = s.envelope;
        s.consumed = true;
        s.occupied = false;
        if (m_count > 0)
            --m_count;
    }
    return n;
}

std::uint8_t CommandQueue::peekReady(CycleId cycle, CommandEnvelope *out,
                                     std::size_t *slots, std::uint8_t max) const noexcept
{
    if (!out || !slots) return 0;
    if (max > kMaxCommandsPerCycle) max = kMaxCommandsPerCycle;
    std::uint8_t n = 0;
    for (std::size_t i = 0; i < m_slots.size() && n < max; ++i) {
        const auto &slot = m_slots[i];
        if (!slot.occupied || slot.consumed || cycle < slot.envelope.validFromCycle) continue;
        out[n] = slot.envelope; slots[n++] = i;
    }
    return n;
}

void CommandQueue::consumeSlots(const std::size_t *slots, std::uint8_t count) noexcept
{
    for (std::uint8_t i = 0; i < count; ++i) {
        auto &slot = m_slots[slots[i]];
        if (slot.occupied) { slot.occupied = false; slot.consumed = true; --m_count; }
    }
}

std::size_t CommandTable::freeSlots() const noexcept
{
    std::size_t n = 0;
    for (const auto &entry : m_entries) if (!entry.used) ++n;
    return n;
}
bool CommandTable::allTerminal() const noexcept
{
    for (const auto &entry : m_entries) if (entry.used && !isTerminal(entry.state)) return false;
    return true;
}

void ProtectiveStopLatch::raise(const char *reason, CommandId related) noexcept
{
    m_raised = true;
    m_reason = reason ? reason : "protective stop";
    m_related = related;
}

void ProtectiveStopLatch::clear() noexcept
{
    m_raised = false;
    m_reason = nullptr;
    m_related = CommandId{};
}

void SnapshotSeqLock::publish(const MotionSnapshot &plain) noexcept
{
    const std::uint64_t s = m_seq.load(std::memory_order_relaxed);
    m_seq.store(s + 1, std::memory_order_release);  // odd: writing
    m_data = plain;
    m_data.seq = s + 2;
    m_data.valid = true;
    m_seq.store(s + 2, std::memory_order_release);  // even: consistent
}

Result SnapshotSeqLock::read(MotionSnapshot *out, int maxRetries) const noexcept
{
    if (!out)
        return Result::err(Status::InvalidArgument, "null snapshot output");
    if (maxRetries <= 0)
        maxRetries = 1;
    for (int i = 0; i < maxRetries; ++i) {
        if (m_injectFails > 0) {
            --m_injectFails;
            continue;
        }
        const std::uint64_t s1 = m_seq.load(std::memory_order_acquire);
        if ((s1 & 1ull) != 0)
            continue;  // writer in progress
        MotionSnapshot copy = m_data;
        const std::uint64_t s2 = m_seq.load(std::memory_order_acquire);
        if (s1 == s2 && (s2 & 1ull) == 0) {
            *out = copy;
            out->valid = copy.valid;
            return Result::ok();
        }
    }
    out->valid = false;
    out->ageWhenCopied = DurationNs{0};
    return Result::err(Status::SeqLockInvalid, "seq-lock read failed; snapshot invalidated by age, do not reuse last target");
}

CommandTable::Entry *CommandTable::findEntry(CommandId id) noexcept
{
    for (auto &e : m_entries) {
        if (e.used && e.envelope.commandId == id)
            return &e;
    }
    return nullptr;
}

const CommandTable::Entry *CommandTable::findEntry(CommandId id) const noexcept
{
    for (const auto &e : m_entries) {
        if (e.used && e.envelope.commandId == id)
            return &e;
    }
    return nullptr;
}

CommandTable::Entry *CommandTable::allocEntry() noexcept
{
    for (auto &e : m_entries) {
        if (!e.used)
            return &e;
    }
    return nullptr;
}

void CommandTable::pushEvent(CommandId id, Generation g, CommandState s, Status r,
                             CycleId cycle, const char *detail) noexcept
{
    if (m_eventCount < kEventQueueCapacity) {
        const std::uint8_t i = static_cast<std::uint8_t>((m_eventHead + m_eventCount) % kEventQueueCapacity);
        m_events[i] = CommandEvent{id, g, s, r, cycle, detail};
        ++m_eventCount;
        return;
    }
    // 满：丢最旧事件并计数；关键终态仍留在表内。覆盖头槽。
    m_events[m_eventHead] = CommandEvent{id, g, s, r, cycle, "event overflow; earlier event dropped"};
    m_eventHead = static_cast<std::uint8_t>((m_eventHead + 1) % kEventQueueCapacity);
}

Result CommandTable::receive(const CommandEnvelope &cmd, CycleId now, ConfigGeneration cfg,
                             SessionEpoch epoch) noexcept
{
    if (cmd.protocolVersion != kCommandProtocolVersion)
        return Result::err(Status::Rejected, "unsupported command protocol version");
    if (!(cmd.sessionEpoch == epoch))
        return Result::err(Status::Rejected, "session epoch mismatch; stale session commands are invalid");
    if (!(cmd.configGeneration == cfg))
        return Result::err(Status::Rejected, "config generation mismatch");
    if (cmd.expiresAtCycle.value != 0 && !(now < cmd.expiresAtCycle))
        return Result::err(Status::Expired, "command already expired; not used as target");
    if (cmd.commandId.value == 0)
        return Result::err(Status::InvalidArgument, "command id must be nonzero");

    if (Entry *ex = findEntry(cmd.commandId)) {
        if (!isTerminal(ex->state))
            return Result::err(Status::Duplicate, "duplicate command id still in flight");
        return Result::err(Status::Rejected, "terminal command id cannot re-enter; use a new id or new session");
    }

    Entry *slot = allocEntry();
    if (!slot)
        return Result::err(Status::QueueFull, "command table full; not dropped silently");
    slot->used = true;
    slot->envelope = cmd;
    slot->state = CommandState::Received;
    slot->generation = Generation{slot->generation.value + 1};
    slot->lastCycle = now;
    pushEvent(cmd.commandId, slot->generation, slot->state, Status::Ok, now, nullptr);
    return Result::ok();
}

Result CommandTable::transition(CommandId id, CommandState to, CycleId now, Status reason,
                                const char *detail) noexcept
{
    Entry *e = findEntry(id);
    if (!e)
        return Result::err(Status::InvalidArgument, "unknown command id");
    if (!canTransition(e->state, to))
        return Result::err(Status::Rejected, "illegal command state transition");
    if (m_failCount > 0 && to == m_failState) {
        --m_failCount;
        return Result::err(Status::Faulted, "TEST injected transition failure; state unchanged");
    }
    e->state = to;
    e->lastCycle = now;
    if (to == CommandState::Active) {
        m_active = id;
        m_activeState = to;
    } else if (m_active == id) {
        m_activeState = to;
        if (isTerminal(to))
            m_active = CommandId{};
    }
    pushEvent(id, e->generation, to, reason, now, detail);
    return Result::ok();
}

bool CommandTable::find(CommandId id, CommandState *state, const CommandEnvelope **env) const noexcept
{
    const Entry *e = findEntry(id);
    if (!e)
        return false;
    if (state)
        *state = e->state;
    if (env)
        *env = &e->envelope;
    return true;
}

const CommandEnvelope *CommandTable::activeEnvelope() const noexcept
{
    const Entry *e = findEntry(m_active);
    return e ? &e->envelope : nullptr;
}

void CommandTable::expireAt(CycleId now) noexcept
{
    for (auto &e : m_entries) {
        if (!e.used || isTerminal(e.state))
            continue;
        if (e.envelope.expiresAtCycle.value == 0)
            continue;
        if (now < e.envelope.expiresAtCycle)
            continue;
        const CommandState next = (e.state == CommandState::Received)
            ? CommandState::Rejected
            : CommandState::Faulted;
        if (!canTransition(e.state, next))
            continue;
        e.state = next;
        e.lastCycle = now;
        if (m_active == e.envelope.commandId) {
            m_activeState = next;
            m_active = CommandId{};
        }
        pushEvent(e.envelope.commandId, e.generation, next, Status::Expired, now,
                  "expired; must not continue as target");
    }
}

std::uint8_t CommandTable::drainEvents(CommandEvent *out, std::uint8_t max) noexcept
{
    if (!out || max == 0)
        return 0;
    std::uint8_t n = 0;
    while (m_eventCount > 0 && n < max) {
        out[n++] = m_events[m_eventHead];
        m_eventHead = static_cast<std::uint8_t>((m_eventHead + 1) % kEventQueueCapacity);
        --m_eventCount;
    }
    return n;
}

}  // namespace motion
