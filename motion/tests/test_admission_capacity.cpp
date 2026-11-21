// 有界队列/命令表/回执协议回归，全部在单一串行owner中运行，不接硬件。
#include "motion/motion_service.h"
#include "test_support.h"
using namespace motion;
static CommandEnvelope command(unsigned id) {
    CommandEnvelope c;c.commandId=CommandId{id};c.type=CommandType::SCurveMove;return c;
}
static void finish(MotionService &s, unsigned id) {
    expect_true(s.table().transition(CommandId{id},CommandState::Accepted,CycleId{1},Status::Ok,"test").isOk(),"accept");
    expect_true(s.table().transition(CommandId{id},CommandState::Active,CycleId{1},Status::Ok,"test").isOk(),"activate");
    expect_true(s.table().transition(CommandId{id},CommandState::Completed,CycleId{1},Status::Ok,"test").isOk(),"complete");
}
int main() {
    MotionService longRun;CommandReceipt receipt;
    for(unsigned id=1;id<=96;++id) {
        if(id==33 || id==65) {
            expect_true(longRun.table().freeSlots()==0,"terminal history remains bounded at 32");
            expect_true(longRun.rotateTerminalSession().isOk(),"explicit safe session rotation");
        }
        auto client=longRun.makeClient();
        expect_true(client.submit(command(id)).isOk(),"96 submissions enqueue");
        expect_true(longRun.ingestAtDeadline(CycleId{id}).isOk(),"96 admissions succeed with explicit rotations");
        expect_true(longRun.takeReceipt(&receipt) && receipt.result.isOk() && receipt.commandId.value==id,"every dequeued command has receipt");
        finish(longRun,id);
    }
    expect_true(longRun.epoch().value==3,"bounded history rotation advanced epoch twice");
    auto client=longRun.makeClient();client.submit(command(96));
    expect_true(!longRun.ingestAtDeadline(CycleId{100}).isOk(),"terminal ID replay refused in same epoch");
    expect_true(longRun.takeReceipt(&receipt) && !receipt.result.isOk(),"replay rejection acknowledged");

    MotionService atomic;auto a=atomic.makeClient();
    for(unsigned id=1;id<=31;++id) {
        auto c=command(id);c.sessionEpoch=atomic.epoch();c.configGeneration=atomic.configGeneration();
        expect_true(atomic.table().receive(c,CycleId{1},atomic.configGeneration(),atomic.epoch()).isOk(),"preload 31 entries");
    }
    expect_true(a.submit(command(100)).isOk() && a.submit(command(101)).isOk(),"queue admits two before table-capacity check");
    expect_true(atomic.ingestAtDeadline(CycleId{2}).status==Status::QueueFull,"table competition produces explicit full");
    expect_true(atomic.table().freeSlots()==1 && !atomic.table().find(CommandId{100},nullptr,nullptr) &&
        !atomic.table().find(CommandId{101},nullptr,nullptr),"no partial ready-batch admission");
    expect_true(atomic.takeReceipt(&receipt) && !receipt.result.isOk(),"first member receives rollback rejection");
    expect_true(atomic.takeReceipt(&receipt) && receipt.result.status==Status::QueueFull,"failing member receives capacity rejection");
    expect_true(!atomic.rotateTerminalSession().isOk(),"nonterminal entries prevent session reset");

    MotionService pressure;auto p=pressure.makeClient();
    for(unsigned id=1;id<=32;++id) expect_true(p.submit(command(id)).isOk(),"fill command queue");
    expect_true(p.submit(command(33)).status==Status::QueueFull,"queue full rejected before consumption");
    for(unsigned i=0;i<4;++i) expect_true(pressure.ingestAtDeadline(CycleId{1}).isOk(),"fill bounded receipt channel");
    expect_true(pressure.pendingReceipts()==32 && pressure.commands().empty(),"32 receipts retained without overwrite");
    expect_true(p.submit(command(33)).isOk(),"queued before table refusal is still only queue-admitted");
    expect_true(pressure.ingestAtDeadline(CycleId{2}).status==Status::QueueFull && pressure.commands().size()==1,
                "receipt backpressure keeps command in queue");
    int count=0;while(pressure.takeReceipt(&receipt)) ++count;
    expect_true(count==32,"all original receipts retained");
    expect_true(p.cancel(CommandId{1},CycleId{1}).isOk(),"cancel queued behind ordinary full-table command");
    expect_true(pressure.ingestAtDeadline(CycleId{2}).status==Status::QueueFull,"ordinary table full reported after control");
    CommandState state;
    expect_true(pressure.table().find(CommandId{1},&state,nullptr) && state==CommandState::Rejected,"cancel processed despite normal table exhaustion");
    count=0;while(pressure.takeReceipt(&receipt)) ++count;
    expect_true(count==2 && pressure.commands().empty(),"control and ordinary refusal both have receipts, no ticket loss");
    for(unsigned id=2;id<=32;++id)
        pressure.table().transition(CommandId{id},CommandState::Rejected,CycleId{3},Status::Ok,"test close");
    expect_true(pressure.rotateTerminalSession().isOk(),"all-terminal drained state can rotate");
    auto fresh=pressure.makeClient();fresh.submit(command(1));pressure.ingestAtDeadline(CycleId{4});
    expect_true(!pressure.rotateTerminalSession().isOk(),"pending receipt/nonterminal prevent rotation");
    pressure.takeReceipt(&receipt);
    pressure.table().transition(CommandId{1},CommandState::Accepted,CycleId{4},Status::Ok,"test");
    p.cancel(CommandId{1},CycleId{4});
    expect_true(!pressure.ingestAtDeadline(CycleId{4}).isOk(),"stale client cancel rejected after rotation");
    expect_true(pressure.table().find(CommandId{1},&state,nullptr) && state==CommandState::Accepted,"stale cancel cannot touch new epoch ticket");
    expect_true(pressure.takeReceipt(&receipt) && !receipt.result.isOk(),"stale control refusal acknowledged");
    fresh.cancel(CommandId{1},CycleId{4});pressure.ingestAtDeadline(CycleId{4});
    expect_true(pressure.takeReceipt(&receipt) && receipt.result.isOk() && receipt.state==CommandState::Cancelled,"fresh client cancellation confirmed");
    p.submit(command(100));
    expect_true(!pressure.ingestAtDeadline(CycleId{5}).isOk(),"stale ordinary client rejected after rotation");
    expect_true(pressure.takeReceipt(&receipt) && !receipt.result.isOk() &&
        !pressure.table().find(CommandId{100},nullptr,nullptr),"stale ordinary rejection is explicit and does not reserve ID");
    fresh.submit(command(100));pressure.ingestAtDeadline(CycleId{5});
    expect_true(pressure.takeReceipt(&receipt) && receipt.result.isOk(),"fresh epoch may use ID refused from stale epoch");
    MotionService sameCycle;auto sameClient=sameCycle.makeClient();
    sameClient.submit(command(1));sameClient.cancel(CommandId{1},CycleId{1});
    expect_true(sameCycle.ingestAtDeadline(CycleId{1}).isOk(),"same-ready-batch cancellation accepted after new command admission");
    expect_true(sameCycle.table().find(CommandId{1},&state,nullptr) && state==CommandState::Rejected,
                "new command cannot evade its queued cancellation");
    // 回执背压不能阻止已有票据过期；队列本身仍不得被提前消费。
    MotionService expiryPressure;auto expiryClient=expiryPressure.makeClient();
    for(unsigned id=1;id<=32;++id) {
        auto c=command(id);if(id==1)c.expiresAtCycle=CycleId{2};
        expect_true(expiryClient.submit(c).isOk(),"enqueue receipt-pressure expiry fixture");
    }
    for(unsigned i=0;i<4;++i) expiryPressure.ingestAtDeadline(CycleId{1});
    expiryClient.submit(command(33));
    expect_true(expiryPressure.ingestAtDeadline(CycleId{2}).status==Status::QueueFull &&
        expiryPressure.commands().size()==1,"expiry does not bypass receipt backpressure");
    expect_true(expiryPressure.table().find(CommandId{1},&state,nullptr) && state==CommandState::Rejected,
        "existing command expires even when receipts cannot drain");

    MotionService guards;auto guardClient=guards.makeClient();
    guardClient.submit(command(1));guards.ingestAtDeadline(CycleId{1});finish(guards,1);
    expect_true(!guards.rotateTerminalSession().isOk(),"terminal table still cannot discard unacknowledged receipt");
    guards.takeReceipt(&receipt);
    auto future=command(2);future.validFromCycle=CycleId{999};guardClient.submit(future);
    expect_true(!guards.rotateTerminalSession().isOk(),"future queued envelope independently prevents rotation");
    guards.ingestAtDeadline(CycleId{999});guards.takeReceipt(&receipt);finish(guards,2);
    expect_true(guards.rotateTerminalSession().isOk(),"rotation succeeds only after both guards clear");
    return test_summary("test_admission_capacity");
}
