#include "motion/ipc.h"
#include "motion/motion_service.h"
#include "test_support.h"

using namespace motion;

int main()
{
    CommandQueue q;
    CommandEnvelope a{};
    a.commandId = CommandId{1};
    a.validFromCycle = CycleId{5};
    expect_true(q.push(a).isOk(), "push a");
    CommandEnvelope out[4];
    expect_eq_i(q.popReady(CycleId{4}, out, 4), 0, "not yet valid");
    expect_eq_i(q.popReady(CycleId{5}, out, 4), 1, "valid at cycle 5");

    CommandQueue full;
    for (int i = 0; i < static_cast<int>(kCommandTableCapacity); ++i) {
        CommandEnvelope e{};
        e.commandId = CommandId{static_cast<std::uint64_t>(i + 1)};
        expect_true(full.push(e).isOk(), "fill");
    }
    CommandEnvelope extra{};
    extra.commandId = CommandId{999};
    expect_true(full.push(extra).status == Status::QueueFull, "full queue rejects");

    SnapshotSeqLock lock;
    MotionSnapshot snap{};
    snap.activeCommand = CommandId{42};
    snap.valid = true;
    lock.publish(snap);
    MotionSnapshot got{};
    expect_true(lock.read(&got).isOk() && got.valid && got.activeCommand == CommandId{42}, "seq lock read");

    lock.setInjectedFailCount(kSeqLockMaxRetries);
    MotionSnapshot stale{};
    stale.activeCommand = CommandId{42};  // 调用方若错误保留
    const Result bad = lock.read(&stale);
    expect_true(bad.status == Status::SeqLockInvalid, "injected seq-lock failure");
    expect_true(!stale.valid, "failed read invalidates output; must not apply as new target");

    MotionService svc;
    MotionClient c = svc.makeClient();
    CommandEnvelope cmd{};
    cmd.commandId = CommandId{3};
    cmd.expiresAtCycle = CycleId{4};
    cmd.type = CommandType::TrapezoidMove;
    expect_true(c.submit(cmd).isOk(), "submit expiring cmd");
    svc.ingestAtDeadline(CycleId{1});
    CommandState st{};
    expect_true(svc.table().find(CommandId{3}, &st, nullptr) && st == CommandState::Received, "received");
    svc.ingestAtDeadline(CycleId{4});
    expect_true(svc.table().find(CommandId{3}, &st, nullptr) && st == CommandState::Rejected,
                "expired command rejected, not reused as target");

    // 读锁失败后客户端不得把旧快照当本拍目标
    MotionSnapshot published{};
    published.activeCommand = CommandId{3};
    published.valid = true;
    svc.snapshots().publish(published);
    MotionSnapshot first{};
    expect_true(c.readSnapshot(&first).isOk() && first.valid, "first snapshot ok");
    svc.snapshots().setInjectedFailCount(kSeqLockMaxRetries);
    MotionSnapshot second = first;  // 若实现错误可能原样留下
    const Result r2 = c.readSnapshot(&second);
    expect_true(r2.status == Status::SeqLockInvalid && !second.valid,
                "client treats seq-lock failure as no valid snapshot");

    return test_summary("test_ipc_expiry");
}
