#ifndef MOTION_COMMAND_H
#define MOTION_COMMAND_H

// 命令信封、状态机与事件。Accepted、PDO 提交、反馈确认与 Completed 是不同阶段。
// 线协议不传指针、QObject、虚表或 STL 容器；下列结构为固定容量值类型。

#include "motion/result.h"
#include "motion/types.h"

#include <cstdint>

namespace motion {

inline constexpr std::uint16_t kCommandProtocolVersion = 1;
inline constexpr std::size_t kCommandPayloadBytes = 128;

enum class CommandType : std::uint16_t {
    None = 0,
    Enable = 1,
    Disable = 2,
    TrapezoidMove = 3,
    SCurveMove = 4,
    Cancel = 5,
    ProtectiveStop = 6,
    ResetFault = 7,
    StartBalance = 8,               // 刚度应用：阶段 A（阈值由应用传入，本模块不填未验证数值）
    StartSynchronousLoading = 9,    // 刚度应用：阶段 B
    SetReferenceSource = 10
};

enum class CommandState : std::uint8_t {
    Received = 0,
    Rejected,
    Accepted,
    Active,
    Stopping,
    Completed,
    Cancelled,
    Faulted
};

struct CommandEnvelope {
    std::uint16_t protocolVersion = kCommandProtocolVersion;
    std::uint16_t payloadSize = 0;
    SessionEpoch sessionEpoch;
    CommandId commandId;
    ConfigGeneration configGeneration;
    AxisGroupId axisGroup;
    LeaseId leaseId;
    CycleId validFromCycle;
    CycleId expiresAtCycle;
    CommandType type = CommandType::None;
    std::uint8_t payload[kCommandPayloadBytes]{};
};

struct CommandEvent {
    CommandId commandId;
    Generation generation;
    CommandState state = CommandState::Received;
    Status reason = Status::Ok;
    CycleId cycle;
    const char *detail = nullptr;
};

// 状态迁移表（架构 §5）。终态只能经新命令 ID 或显式复位后的新会话再次进入 Received。
inline bool isTerminal(CommandState s)
{
    return s == CommandState::Rejected || s == CommandState::Completed
        || s == CommandState::Cancelled || s == CommandState::Faulted;
}

inline bool canTransition(CommandState from, CommandState to)
{
    if (from == to)
        return true;
    switch (from) {
    case CommandState::Received:
        return to == CommandState::Accepted || to == CommandState::Rejected;
    case CommandState::Accepted:
        return to == CommandState::Active || to == CommandState::Cancelled
            || to == CommandState::Faulted;
    case CommandState::Active:
        return to == CommandState::Stopping || to == CommandState::Completed
            || to == CommandState::Cancelled || to == CommandState::Faulted;
    case CommandState::Stopping:
        return to == CommandState::Completed || to == CommandState::Faulted;
    case CommandState::Rejected:
    case CommandState::Completed:
    case CommandState::Cancelled:
    case CommandState::Faulted:
        return false;
    }
    return false;
}

}  // namespace motion

#endif  // MOTION_COMMAND_H
