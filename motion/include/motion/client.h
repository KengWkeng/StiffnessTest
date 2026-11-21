#ifndef MOTION_CLIENT_H
#define MOTION_CLIENT_H

// 非实时运动客户端契约。UI / 试验执行器应通过本接口提交命令与读取快照，
// 不得持有周期对象引用，也不得直接写 PDO 或旧 IMotor。
// 本核心不依赖 Qt；Qt 适配放在冻结后的交界层。

#include "motion/command.h"
#include "motion/ipc.h"
#include "motion/result.h"
#include "motion/types.h"

namespace motion {

class MotionService;  // 定义见 motion_service.h

class MotionClient {
public:
    explicit MotionClient(CommandQueue *commands,
                          ProtectiveStopLatch *protective,
                          SnapshotSeqLock *snapshots,
                          SessionEpoch epoch,
                          ConfigGeneration config) noexcept;

    Result submit(const CommandEnvelope &cmd) noexcept;
    Result cancel(CommandId id, CycleId validFrom) noexcept;
    Result protectiveStop(const char *reason, CommandId related) noexcept;

    // 读取最新完整快照。失败（序号锁）时 out->valid=false，不得沿用调用方持有的旧目标。
    Result readSnapshot(MotionSnapshot *out) noexcept;

    SessionEpoch epoch() const noexcept { return m_epoch; }

private:
    CommandQueue *m_commands;
    ProtectiveStopLatch *m_protective;
    SnapshotSeqLock *m_snapshots;
    SessionEpoch m_epoch;
    ConfigGeneration m_config;
};

}  // namespace motion

#endif  // MOTION_CLIENT_H
