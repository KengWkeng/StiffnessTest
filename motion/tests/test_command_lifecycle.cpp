#include "motion/command.h"
#include "motion/ipc.h"
#include "motion/motion_service.h"
#include "test_support.h"

using namespace motion;

int main()
{
    expect_true(canTransition(CommandState::Received, CommandState::Accepted), "Received->Accepted");
    expect_true(canTransition(CommandState::Received, CommandState::Rejected), "Received->Rejected");
    expect_true(!canTransition(CommandState::Received, CommandState::Active), "Received cannot skip to Active");
    expect_true(!canTransition(CommandState::Completed, CommandState::Received), "terminal cannot return");
    expect_true(canTransition(CommandState::Active, CommandState::Stopping), "Active->Stopping");
    expect_true(canTransition(CommandState::Stopping, CommandState::Completed), "Stopping->Completed");
    expect_true(!canTransition(CommandState::Stopping, CommandState::Active), "Stopping cannot return to Active");

    CommandTable table;
    CommandEnvelope cmd{};
    cmd.protocolVersion = kCommandProtocolVersion;
    cmd.sessionEpoch = SessionEpoch{1};
    cmd.configGeneration = ConfigGeneration{1};
    cmd.commandId = CommandId{10};
    cmd.validFromCycle = CycleId{1};
    cmd.expiresAtCycle = CycleId{20};
    cmd.type = CommandType::TrapezoidMove;

    expect_true(table.receive(cmd, CycleId{1}, ConfigGeneration{1}, SessionEpoch{1}).isOk(), "receive ok");
    CommandState st{};
    expect_true(table.find(CommandId{10}, &st, nullptr) && st == CommandState::Received, "stored as Received");
    expect_true(table.receive(cmd, CycleId{1}, ConfigGeneration{1}, SessionEpoch{1}).status == Status::Duplicate,
                "duplicate in-flight id");
    expect_true(table.transition(CommandId{10}, CommandState::Accepted, CycleId{2}, Status::Ok, nullptr).isOk(),
                "accept");
    expect_true(table.transition(CommandId{10}, CommandState::Active, CycleId{3}, Status::Ok, nullptr).isOk(),
                "activate");
    expect_true(table.transition(CommandId{10}, CommandState::Completed, CycleId{4}, Status::Ok, nullptr).isOk(),
                "complete from Active");
    expect_true(table.receive(cmd, CycleId{5}, ConfigGeneration{1}, SessionEpoch{1}).status == Status::Rejected,
                "terminal id cannot re-enter");

    CommandEnvelope stale = cmd;
    stale.commandId = CommandId{11};
    stale.sessionEpoch = SessionEpoch{99};
    expect_true(table.receive(stale, CycleId{5}, ConfigGeneration{1}, SessionEpoch{1}).status == Status::Rejected,
                "stale session rejected");

    CommandEnvelope exp = cmd;
    exp.commandId = CommandId{12};
    exp.expiresAtCycle = CycleId{5};
    expect_true(table.receive(exp, CycleId{5}, ConfigGeneration{1}, SessionEpoch{1}).status == Status::Expired,
                "already expired not received as target");

    CommandEnvelope later = cmd;
    later.commandId = CommandId{13};
    later.expiresAtCycle = CycleId{8};
    expect_true(table.receive(later, CycleId{6}, ConfigGeneration{1}, SessionEpoch{1}).isOk(), "receive expiring later");
    table.expireAt(CycleId{8});
    expect_true(table.find(CommandId{13}, &st, nullptr) && st == CommandState::Rejected,
                "expireAt rejects received expired command");

    MotionService svc;
    MotionClient client = svc.makeClient();
    CommandEnvelope mv{};
    mv.commandId = CommandId{21};
    mv.type = CommandType::TrapezoidMove;
    mv.expiresAtCycle = CycleId{50};
    expect_true(client.submit(mv).isOk(), "client submit");
    svc.ingestAtDeadline(CycleId{1});
    expect_true(svc.table().find(CommandId{21}, &st, nullptr) && st == CommandState::Received, "ingested");
    expect_true(svc.table().transition(CommandId{21}, CommandState::Accepted, CycleId{2}, Status::Ok, nullptr).isOk(),
                "accepted");
    expect_true(client.cancel(CommandId{21}, CycleId{3}).isOk(), "cancel queued");
    svc.ingestAtDeadline(CycleId{3});
    expect_true(svc.table().find(CommandId{21}, &st, nullptr) && st == CommandState::Cancelled,
                "accepted command cancelled");

    expect_true(client.protectiveStop("test stop", CommandId{21}).isOk(), "protective latch");
    expect_true(svc.protective().isRaised(), "protective is independent of command queue");

    return test_summary("test_command_lifecycle");
}
