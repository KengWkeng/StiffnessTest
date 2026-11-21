// TEST_SYNTHETIC_TICK：独立脚本反馈，不把输出回显作测量。无Qt/时钟等待/硬件。
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <limits>
#include <new>
#include <cstdlib>
#include "motion/simulated_runtime.h"
#include "test_support.h"
using namespace motion;

// 只在cycleOnce期间计数，证明本切片不偷偷使用堆分配。
static bool trackAllocations = false;
static int allocations = 0;
void *operator new(std::size_t n) {
    if (trackAllocations) ++allocations;
    if (auto *p=std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void *operator new[](std::size_t n) { return ::operator new(n); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p,std::size_t) noexcept { std::free(p); }
void operator delete[](void *p,std::size_t) noexcept { std::free(p); }

class ScriptedAxis final : public IAxis {
public:
    ScriptedAxis() {
        prof.capabilities.csp=true; prof.capabilities.hasPositionActual=true;
        kin.countsPerMetre=1000000; kin.direction=1;
        fb.axis=AxisId{1}; fb.positionValid=fb.velocityValid=fb.busValid=true;
        fb.operational=fb.enabled402=true;fb.velocitySource=VelocitySource::DriveObject;
    }
    AxisId id() const noexcept override { return AxisId{1}; }
    const DriveProfile &profile() const noexcept override { return prof; }
    const Kinematics &kinematics() const noexcept override { return kin; }
    AxisFeedback feedback() const noexcept override { return fb; }
    AxisCommandState commandState() const noexcept override { return cmd; }
    Result applyPositionCommand(const CycleContext &,Metres q,MetresPerSecond v,MetresPerSecond2 a) noexcept override {
        ++attempts; attemptedQ=q; // 即使返回错误，这次调用/副作用也不能被runtime抹掉。
        if (failNext) { failNext=false; ++failedCalls;return Result::err(Status::Faulted,"TEST apply attempted failure"); }
        ++successes;cmd.axis=id();cmd.qCmd=q;cmd.vCmd=v;cmd.aCmd=a;cmd.valid=true;
        return Result::ok(); // 不修改fb；两者确实独立。
    }
    void latchFault(const char *) noexcept override {}
    DriveProfile prof{};Kinematics kin{};AxisFeedback fb{};AxisCommandState cmd{};
    int attempts=0,successes=0,failedCalls=0;bool failNext=false;Metres attemptedQ{};
};

struct Rig {
    MotionService service;
    ScriptedAxis axis;
    TrajectoryPlayer player;
    SimulatedRuntime runtime{DurationNs::from_ms(10),DurationNs::from_ms(20)};
    CommandEnvelope envelope{};
    InitialCommandState initial{};
    bool quietTick=false;
    DurationNs period;
    Rig(bool policy=true, bool sCurve=false, double start=0, DurationNs tickPeriod=DurationNs::from_ms(10), double travel=0.001)
        : runtime(tickPeriod, DurationNs{tickPeriod.ns*2}), period(tickPeriod) {
        PlanRequest p{};p.axis=axis.id();p.configGeneration=service.configGeneration();
        p.start.q=Metres{start};p.end.q=Metres{start+travel};
        axis.fb.q=Metres{start};axis.kin.zeroOffset=Metres{start};
        if(sCurve){p.kind=PlannerKind::SCurve;p.limits.jmax=MetresPerSecond3{1};}
        p.limits.vmax=MetresPerSecond{0.01};p.limits.amax=MetresPerSecond2{0.1};
        p.limits.qMin=Metres{start-1};p.limits.qMax=Metres{start+1};
        const auto plan=prepareTrajectory(p);expect_true(plan.result.isOk(),"explicit synthetic plan");
        expect_true(player.load(plan.segment).isOk(),"load prepared segment");
        runtime.attachService(&service);runtime.attachAxis(&axis);runtime.attachPlayer(&player);
        GroupLimits limits{};limits.count=1;limits.axes[0]={axis.id(),p.limits.qMin,p.limits.qMax,p.limits.vmax,p.limits.amax,true};
        runtime.setGroupLimits(limits);
        if(policy)expect_true(runtime.setFeedbackMaxAge(DurationNs::from_ms(30)).isOk(),"explicit age policy");
        envelope.commandId=CommandId{1};envelope.sessionEpoch=service.epoch();envelope.configGeneration=service.configGeneration();
        envelope.type=sCurve ? CommandType::SCurveMove : CommandType::TrapezoidMove;envelope.validFromCycle=CycleId{1};envelope.expiresAtCycle=CycleId{1000};
        initial.command=envelope.commandId;initial.generation=Generation{1};
        initial.q.count=initial.v.count=1;
        initial.q.axisSlots[0]={axis.id(),Metres{start},true};initial.v.axisSlots[0]={axis.id(),MetresPerSecond{0},true};
    }
    Result tick() {
        const int before=allocations;trackAllocations=true;
        const auto result=runtime.cycleOnce();trackAllocations=false;
        if(!quietTick || allocations!=before)expect_true(allocations==before,"cycle has no heap allocations");
        if(!quietTick || runtime.lastTick().hardwareFeedbackValid)expect_true(!runtime.lastTick().hardwareFeedbackValid,"hardware feedback remains false");
        return result;
    }
    void feedback(std::uint64_t seq=0) {
        axis.fb.seq=seq ? seq : runtime.lastCycle().id.value+1;
        axis.fb.sampleTime=TimeNs{runtime.lastCycle().nominal.ns+period.ns};
        axis.fb.age=DurationNs{0}; // 故意不由输出生成q/v。
    }
    void queue() {expect_true(runtime.submitPrepared(envelope,initial).isOk(),"queue synthetic program");}
    void admit() {
        queue();expect_true(tick().status==Status::NotActive,"queue admission waits for receipt consumption");
        expect_true(axis.attempts==0 && player.elapsed().ns==0,"no output before receipt");
        CommandReceipt receipt;expect_true(runtime.takeReceipt(&receipt) && receipt.result.isOk(),"take admission receipt via runtime");
        expect_true(!runtime.takeReceipt(&receipt),"receipts drained");
    }
    CommandState state() {CommandState s=CommandState::Rejected;const bool found=service.table().find(envelope.commandId,&s,nullptr);if(!quietTick || !found)expect_true(found,"ticket exists");return s;}
};

int main() {
    VirtualClock clock(DurationNs::from_ms(10),DurationNs::from_ms(20));
    clock.advance(DurationNs{0});expect_eq_i(clock.context().dt.ns,10000000,"nominal dt");
    clock.advance(DurationNs::from_ms(50));expect_true(clock.context().overdue && clock.context().skippedCycles>0,"clock marks missed grid");
    expect_eq_i(clock.context().dt.ns,20000000,"clock clamps integration");
    {
        Rig r;r.admit();int outputs=0;
        while(r.state()!=CommandState::Completed && outputs<100) {
            r.feedback();const auto before=r.player.elapsed();const auto expected=sampleTrajectory(r.player.segment(),DurationNs{before.ns+10000000});
            const auto result=r.tick();
            if(!result.isOk())std::printf("UNEXPECTED_TICK_ERROR %s\n",result.reason);
            expect_true(result.isOk(),"per-tick reference succeeds");
            if(!result.isOk())break;
            ++outputs;
            expect_true(r.runtime.lastTick().outputAttempted && r.runtime.lastTick().outputApplied,"apply facts explicit");
            expect_near(r.runtime.lastOutput().q.axisSlots[0].q.v,expected.q.v,1e-12,"output follows sampled plan");
            expect_eq_i(r.player.elapsed().ns,before.ns+10000000,"progress commits once per successful apply");
            expect_near(r.axis.fb.q.v,0,0,"feedback is not output echo");
            MotionSnapshot snap;r.service.makeClient().readSnapshot(&snap);
            expect_true(snap.qAct.count==1 && snap.qAct.axisSlots[0].q.v==0,"snapshot measurement independent of command");
        }
        expect_true(r.state()==CommandState::Completed && r.runtime.lastTick().referenceFinished,"mathematical reference terminal");
        const int calls=r.axis.attempts;const auto elapsed=r.player.elapsed();
        for(int i=0;i<4;++i)expect_true(r.tick().isOk(),"terminal tick benign");
        expect_true(r.axis.attempts==calls && r.player.elapsed().ns==elapsed.ns,"terminal never replays output");
        // 仅通过runtime排入控制命令，填满32项回执；终态不能被背压覆盖/重放。
        for(int i=0;i<32;++i) {
            expect_true(r.runtime.cancelPrepared().isOk(),"terminal cancel queued, not accepted cancellation");
            if(i%8==7)r.tick();
        }
        expect_true(r.service.pendingReceipts()==32 && r.state()==CommandState::Completed,"bounded receipts retain mathematical terminal");
        auto next=r.envelope;next.commandId=CommandId{2};auto initial=r.initial;initial.command=next.commandId;
        expect_true(r.runtime.submitPrepared(next,initial).status==Status::QueueFull && r.service.commands().empty(),"new binding refuses undrained receipts without partial submit");
        expect_true(r.runtime.cancelPrepared().isOk(),"queue one control behind full receipts");r.tick();
        expect_true(r.runtime.lastTick().ingressResult.status==Status::QueueFull && r.service.commands().size()==1,"full receipts retain ingress control");
        CommandReceipt receipt;int receipts=0;
        while(r.runtime.takeReceipt(&receipt)){++receipts;expect_true(receipt.result.status==Status::Rejected,"terminal cancel refusal retained");}
        expect_true(receipts==32,"no receipt overwritten");r.tick();
        expect_true(r.runtime.takeReceipt(&receipt) && receipt.result.status==Status::Rejected && !r.runtime.takeReceipt(&receipt),"retained control gets exactly one receipt");
        expect_true(r.axis.attempts==calls && r.player.elapsed().ns==elapsed.ns && r.state()==CommandState::Completed,"backpressure never replays final output or drops terminal");
        std::printf("BACKPRESSURE receipts=%d retained_control=1 terminal_preserved=1 output_replay=0\n",receipts);
        // runtime使用期结束；同一owner检查原service轮换门禁，此后不再tick。
        expect_true(r.service.rotateTerminalSession().isOk(),"drained mathematical terminal can rotate");
        std::printf("SYNTHETIC_REFERENCE outputs=%d independent_q=0 hardwareFeedbackValid=0\n",calls);
    }
    {
        Rig r(true,true);r.admit();int guard=0;
        while(r.state()!=CommandState::Completed && ++guard<100) {
            r.feedback();const auto expected=sampleTrajectory(r.player.segment(),DurationNs{r.player.elapsed().ns+10000000});
            const auto result=r.tick();expect_true(result.isOk(),"S-curve synthetic tick succeeds");if(!result.isOk())break;
            expect_near(r.runtime.lastOutput().q.axisSlots[0].q.v,expected.q.v,1e-12,"S-curve per-tick reference");
        }
        expect_true(r.state()==CommandState::Completed,"S-curve mathematical terminal only");
    }
    for(int delay : {-10,-20}) {
        Rig r;r.admit();r.feedback();r.tick();const auto elapsed=r.player.elapsed();r.feedback();
        r.runtime.setNextWakeDelay(DurationNs::from_ms(delay));
        expect_true(!r.tick().isOk() && r.axis.attempts==1 && r.player.elapsed().ns==elapsed.ns,"equal/regressed observed clock refuses step without catch-up");
    }
    { Rig r;r.runtime.setFeedbackMaxAge(DurationNs::from_ms(20));r.admit();r.feedback();r.axis.fb.sampleTime=TimeNs{0};
      expect_true(r.tick().isOk(),"explicit feedback age boundary inclusive"); }
    {
        Rig r;r.admit();r.feedback();r.tick();const auto elapsed=r.player.elapsed();
        r.service.table().injectTransitionFailureForTest(CommandState::Stopping);
        expect_true(r.runtime.cancelPrepared().isOk(),"queue cancellation fault injection");r.feedback();
        expect_true(r.tick().status==Status::Faulted && r.runtime.lastTick().ingressResult.status==Status::Faulted,"cancel transition error not masked or treated as successful stop");
        expect_true(r.axis.attempts==1 && r.player.elapsed().ns==elapsed.ns && r.state()==CommandState::Faulted,"cancel failure freezes output and faults ticket");
        CommandReceipt receipt;expect_true(r.runtime.takeReceipt(&receipt) && receipt.result.status==Status::Faulted,"cancel failure receipt retained");
    }
    {
        SimulatedRuntime missing(DurationNs{1},DurationNs{1});
        expect_true(!missing.cycleOnce().isOk() && !missing.lastTick().commandStateValid && !missing.lastTick().outputAttempted,"unassembled runtime cannot invent ticket/output");
        SimulatedRuntime badClock(DurationNs{0},DurationNs{1});
        expect_true(!badClock.cycleOnce().isOk() && !badClock.lastTick().outputAttempted,"invalid clock refuses execution");
    }
    // 预检拒绝和apply尝试失败是不同事实。
    {
        Rig r;r.admit();r.feedback();expect_true(r.tick().isOk(),"first committed output");
        const auto last=r.runtime.lastOutput();const auto elapsed=r.player.elapsed();r.feedback();r.axis.failNext=true;
        expect_true(r.tick().status==Status::Faulted,"apply failure propagated");
        expect_true(r.axis.attempts==2 && r.axis.failedCalls==1 && r.axis.successes==1,"attempt not rolled back");
        expect_true(r.runtime.lastTick().outputAttempted && !r.runtime.lastTick().outputApplied,"failed apply distinct from preflight");
        expect_true(r.player.elapsed().ns==elapsed.ns && r.runtime.lastOutput().q.axisSlots[0].q.v==last.q.axisSlots[0].q.v,"failed apply keeps committed progress/output");
        expect_true(r.state()==CommandState::Faulted,"failed output is not successful ticket");
        r.tick();expect_true(r.axis.attempts==2 && r.runtime.lastOutputResult().status==Status::Faulted,"failure retained, no retry replay");
        std::printf("OUTPUT_FAILURE attempted=2 successful=1 failed=1 progress_preserved=1\n");
    }
    {
        Rig r;r.admit();r.feedback();r.axis.failNext=true;r.tick();
        expect_true(r.axis.attempts==1 && r.player.elapsed().ns==0 && !r.player.isActive() && r.runtime.lastOutput().q.count==0,"failed first apply creates no fake Hold/output");
    }
    for(int kind=0;kind<7;++kind) {
        Rig r;
        switch(kind){
        case 0:r.initial.q.axisSlots[0].valid=false;break;
        case 1:r.initial.v.axisSlots[0].valid=false;break;
        case 2:r.initial.q.axisSlots[0].q.v=0.1;break;
        case 3:r.initial.v.axisSlots[0].v.v=0.1;break;
        case 4:r.initial.a.v=std::numeric_limits<double>::quiet_NaN();break;
        case 5:r.initial.command=CommandId{99};break;
        case 6:r.axis.fb.q.v=0.1;break;
        }
        r.admit();r.feedback();expect_true(!r.tick().isOk(),"unknown/mismatched initial state refused");
        expect_true(r.axis.attempts==0 && r.player.elapsed().ns==0 && r.runtime.lastOutput().q.count==0,"initial rejection has no invented zero/Hold");
    }
    { // 注入明显越限的已装载片段，仅用于检查限幅拒绝而非新增规划途径。
        Rig r;auto broken=r.player.segment();broken.knots[0].a.v=100;
        expect_true(r.player.load(broken).isOk(),"test injects malformed segment");r.admit();r.feedback();
        expect_true(r.tick().status==Status::Infeasible && r.runtime.lastTick().constraintScale<0.99,"meaningful constrained step rejected rather than silently retimed");
        expect_true(r.axis.attempts==0 && r.player.elapsed().ns==0,"constrained trial never commits");
    }
    for(int kind=0;kind<2;++kind) {
        Rig r;auto broken=r.player.segment();
        if(kind)r.axis.kin.countsPerMetre=1e308;
        else {broken.knots[0].a.v=std::numeric_limits<double>::quiet_NaN();r.player.load(broken);}
        r.admit();r.feedback();expect_true(r.tick().status==Status::Infeasible,"non-finite reference/count overflow rejected before conversion/apply");
        expect_true(r.axis.attempts==0 && r.player.elapsed().ns==0 && r.runtime.lastOutput().q.count==0,"invalid trial cannot create successful output");
    }
    { Rig r;r.admit();r.feedback();r.service.table().injectTransitionFailureForTest(CommandState::Accepted);
      expect_true(!r.tick().isOk() && r.axis.attempts==0 && r.player.elapsed().ns==0,"Accepted transition failure precedes any apply"); }
    // 每种来源异常都在apply前拒绝；不使用未知值生成Hold。
    for(int kind=0;kind<19;++kind) {
        Rig r(kind!=0);r.admit();r.feedback();
        switch(kind) {
        case 0: break; // 缺显式年龄策略
        case 1:r.axis.fb.positionValid=false;break;
        case 2:r.axis.fb.velocityValid=false;break;
        case 3:r.axis.fb.busValid=false;break;
        case 4:r.axis.fb.operational=false;break;
        case 5:r.axis.fb.enabled402=false;break;
        case 6:r.axis.fb.q.v=std::numeric_limits<double>::quiet_NaN();break;
        case 7:r.axis.fb.seq=0;break;
        case 8:r.axis.fb.sampleTime=TimeNs{30000000};break; // 未来
        case 9:r.axis.fb.sampleTime=TimeNs{-1};break;
        case 10:r.axis.fb.sampleTime=TimeNs{0};r.runtime.setNextWakeDelay(DurationNs::from_ms(50));break;
        case 11:r.axis.fb.age=DurationNs{-1};break;
        case 12:r.axis.kin.countsPerMetre=0;break;
        case 13:r.axis.kin.countsPerMetre=std::numeric_limits<double>::quiet_NaN();break;
        case 14:r.axis.prof.capabilities.csp=false;break;
        case 15:r.runtime.setGroupLimits(GroupLimits{});break;
        case 16:r.axis.fb.axis=AxisId{2};break;
        case 17:r.axis.fb.velocitySource=VelocitySource::None;break;
        case 18:r.axis.fb.velocitySource=static_cast<VelocitySource>(255);break;
        }
        expect_true(!r.tick().isOk(),"invalid source/assembly refused");
        expect_true(r.axis.attempts==0 && !r.runtime.lastTick().outputAttempted,"preflight emits zero apply");
        expect_true(r.player.elapsed().ns==0 && !r.player.isActive() && r.runtime.lastOutput().q.count==0,"preflight preserves unstarted state");
        expect_true(r.state()==CommandState::Rejected,"invalid first command not accepted");
    }
    {
        Rig r;expect_true(!r.runtime.setFeedbackMaxAge(DurationNs{0}).isOk(),"zero age threshold rejected");
        expect_true(!r.runtime.setFeedbackMaxAge(DurationNs{-1}).isOk(),"negative age threshold rejected");
        r.admit();r.axis.fb.seq=1;r.axis.fb.sampleTime=TimeNs{0};expect_true(r.tick().isOk(),"first timestamp zero allowed when actually fresh");
    }
    {
        Rig r;expect_true(r.runtime.setFeedbackMaxAge(DurationNs::from_ms(1)).isOk(),"explicit tight age");
        r.admit();r.feedback();r.axis.fb.sampleTime=TimeNs{0};
        expect_true(r.tick().status==Status::Expired && r.axis.attempts==0,"age recomputed, source-reported zero age cannot hide staleness");
    }
    for(int kind=0;kind<6;++kind) {
        Rig r;r.admit();r.feedback(kind==4?UINT64_MAX:2);expect_true(r.tick().isOk(),"valid first independent sample");
        const auto elapsed=r.player.elapsed();const auto last=r.runtime.lastOutput();const auto old=r.axis.fb;
        r.feedback(3);
        if(kind==0)r.axis.fb.seq=old.seq;
        if(kind==1)r.axis.fb.sampleTime=old.sampleTime;
        if(kind==2)r.axis.fb.sampleTime=TimeNs{old.sampleTime.ns-1};
        if(kind==3)r.axis.fb.seq=1;
        if(kind==4)r.axis.fb.seq=1;
        if(kind==5)r.axis.fb.seq=0;
        expect_true(!r.tick().isOk(),"repeat/regression/wrap refused");
        expect_true(r.axis.attempts==1 && r.player.elapsed().ns==elapsed.ns && r.runtime.lastOutput().q.axisSlots[0].q.v==last.q.axisSlots[0].q.v,"source anomaly cannot progress or output");
        expect_true(r.state()==CommandState::Faulted,"source anomaly faults active ticket, no automatic catchup");
    }
    for(int kind=0;kind<2;++kind) {
        Rig r;r.admit();r.feedback();expect_true(r.tick().isOk(),"before overdue tick");
        const auto elapsed=r.player.elapsed();r.feedback();r.runtime.setNextWakeDelay(DurationNs::from_ms(kind?50:1));
        expect_true(r.tick().status==Status::Timeout && r.axis.attempts==1 && r.player.elapsed().ns==elapsed.ns,"late or skipped tick refuses before step");
        r.feedback();r.tick();expect_true(r.axis.attempts==1,"next nominal tick does not catch up faulted trajectory");
    }
    {
        Rig r;ScriptedAxis second;r.runtime.attachAxis(&second);r.admit();r.feedback();
        expect_true(r.tick().status==Status::Unsupported && r.axis.attempts==0 && second.attempts==0,"dual group rejected before any apply");
    }
    for(int kind=0;kind<2;++kind) {
        Rig r;r.admit();
        if(kind){r.feedback();expect_true(r.tick().isOk(),"activate before cancel");}
        const auto elapsed=r.player.elapsed();const int calls=r.axis.attempts;
        expect_true(r.runtime.cancelPrepared().isOk(),"queue cancellation");r.tick();
        CommandReceipt receipt;expect_true(r.runtime.takeReceipt(&receipt) && receipt.result.isOk(),"cancellation receipt retained");
        if(kind)expect_true(r.state()==CommandState::Stopping && r.runtime.lastTick().frozen,"active cancel is logical freeze, not stopped completion");
        else expect_true(r.state()==CommandState::Rejected,"cancel before activation rejects Received");
        r.axis.fb.q.v=std::numeric_limits<double>::quiet_NaN();r.tick();
        expect_true(r.axis.attempts==calls && r.player.elapsed().ns==elapsed.ns,"stopping/terminal no fabricated Hold from unknown input");
        if(kind)expect_true(!r.service.rotateTerminalSession().isOk(),"Hold is not confirmed terminal stop");
    }
    {
        Rig r;r.envelope.expiresAtCycle=CycleId{3};r.admit();r.feedback();expect_true(r.tick().isOk(),"last live cycle");
        const auto elapsed=r.player.elapsed();r.feedback();expect_true(r.tick().status==Status::Expired,"expiry faults before player step");
        expect_true(r.axis.attempts==1 && r.player.elapsed().ns==elapsed.ns,"expired command never reused as target");
    }
    {
        Rig r;r.admit();r.feedback();r.service.table().injectTransitionFailureForTest(CommandState::Active);
        expect_true(!r.tick().isOk() && r.runtime.lastTick().outputApplied,"successful apply cannot be rolled back by state failure");
        expect_true(r.player.elapsed().ns>0 && r.runtime.lastOutput().q.count==1 && r.state()==CommandState::Faulted,"applied truth retained, ticket not falsely active");
    }
    {
        Rig r;r.admit();r.service.table().injectTransitionFailureForTest(CommandState::Completed);
        int guard=0;while(!r.runtime.lastTick().referenceFinished && ++guard<100){r.feedback();r.tick();}
        expect_true(r.runtime.lastTick().referenceFinished && !r.runtime.lastTick().result.isOk() && r.state()==CommandState::Active,"completion failure preserves actual table state");
        const int calls=r.axis.attempts;const auto elapsed=r.player.elapsed();
        expect_true(r.tick().isOk() && r.state()==CommandState::Completed,"terminal transition retry succeeds");
        expect_true(r.axis.attempts==calls && r.player.elapsed().ns==elapsed.ns && !r.runtime.lastTick().outputAttempted,"terminal retry never replays final output");
    }
    {
        Rig r;r.admit();expect_true(r.runtime.tryAdvanceAsyncSdo(DurationNs::from_ms(1000)).status==Status::WouldBlockSend,"oversized async SDO deferred");
        r.feedback();expect_true(r.tick().isOk() && !r.runtime.lastBudget().sendCrowdedOut,"deferred SDO does not crowd output");
    }
    int translatedCompleted=0, translatedRefused=0;
    // 正式平移矩阵：物理限值不变，连同应用零点/位置限值平移，独立反馈不回显。
    for(double origin : {0.0,0.002,-0.002,0.01,-0.01,0.1,-0.1,1.0,-1.0,100.0,-100.0})
    for(int ms : {1,2,5,10,20}) for(double travel : {0.001,-0.001}) {
        Rig r(true,false,origin,DurationNs::from_ms(ms),travel);r.quietTick=true;r.admit();
        PlanRequest zero{};zero.axis=r.axis.id();zero.end.q=Metres{travel};
        zero.limits=r.player.segment().limitsUsed;zero.limits.qMin=Metres{-1};zero.limits.qMax=Metres{1};
        const auto zeroPlan=prepareTrajectory(zero);expect_true(zeroPlan.result.isOk(),"untranslated reference prepared with same physical v/a");
        int steps=0,limited=0;bool ok=true,facts=true,relative=true,budgetExhausted=false;double maxError=0,maxResidual=0,maxFraction=0,maxBudget=0;
        while(r.state()!=CommandState::Completed && steps<400) {
            r.feedback();const auto elapsed=r.player.elapsed();const auto previousOutput=r.runtime.lastOutput();const auto reference=sampleTrajectory(r.player.segment(),DurationNs{elapsed.ns+r.period.ns});
            const auto untranslated=sampleTrajectory(zeroPlan.segment,DurationNs{elapsed.ns+r.period.ns});
            const double oldQ=r.runtime.lastOutput().q.count ? r.runtime.lastOutput().q.axisSlots[0].q.v : origin;
            const auto result=r.tick();const auto &t=r.runtime.lastTick();
            if(!result.isOk()) {
                std::printf("TRANSLATION_FAILURE q0=%.17g dt_ms=%d travel=%.17g step=%d scale=%.17g residual=%.17g budget=%.17g fraction=%.17g reason=%s\n",
                    origin,ms,travel,steps+1,t.constraintScale,t.numericPositionResidual.v,t.numericPositionBudget.v,t.numericBudgetFraction,result.reason);
                // 100m/1ms压力格允许显式数值预算耗尽，不允许假完成或推进失败拍。
                budgetExhausted=std::fabs(origin)==100 && ms==1 && t.numericModelEvaluated &&
                    !t.numericEnvelopeAccepted && t.numericBudgetFraction>1.0/4096 && !t.outputAttempted &&
                    r.axis.attempts==steps && r.player.elapsed().ns==elapsed.ns &&
                    r.runtime.lastOutput().q.axisSlots[0].q.v==previousOutput.q.axisSlots[0].q.v &&
                    r.state()==CommandState::Faulted;
                ok=false;break;
            }
            ++steps;
            const double output=r.runtime.lastOutput().q.axisSlots[0].q.v;
            const double error=std::fabs((output-origin)-untranslated.q.v);
            const double encodedTravel=(origin+travel)-origin;
            const double frameBound=t.numericPositionBudget.v+2*t.coordinateUlp.v+std::fabs(encodedTravel-travel);
            facts=facts && t.numericModelEvaluated && t.numericEnvelopeAccepted && t.commandStateValid && t.outputAttempted && t.outputApplied && !t.hardwareFeedbackValid &&
                t.feedbackAccepted && r.player.elapsed().ns==elapsed.ns+r.period.ns &&
                t.numericPositionResidual.v==reference.q.v-output &&
                t.numericScaleResidual.v==std::fabs(reference.q.v-oldQ)*std::fabs(1-t.constraintScale) &&
                std::fabs(t.numericPositionResidual.v)<=t.numericPositionBudget.v &&
                t.numericScaleResidual.v<=t.numericPositionBudget.v && t.numericBudgetFraction<=1.0/4096 &&
                r.axis.cmd.qCmd.v==output && r.axis.fb.q.v==origin;
            if(t.constraintMethod==ExecutionMethod::Limited){++limited;facts=facts && t.numericLimitedAccepted && r.runtime.lastSafety().verdict==SafetyVerdict::Limit;}
            relative=relative && std::isfinite(error) && error<=frameBound;
            maxError=std::fmax(maxError,error);maxResidual=std::fmax(maxResidual,std::fabs(t.numericPositionResidual.v));
            maxFraction=std::fmax(maxFraction,t.numericBudgetFraction);maxBudget=std::fmax(maxBudget,t.numericPositionBudget.v);
        }
        const bool completed=ok && r.state()==CommandState::Completed;
        if(completed)++translatedCompleted;
        if(budgetExhausted)++translatedRefused;
        expect_true(completed || budgetExhausted,"coordinate/dt matrix completes or explicitly refuses bounded stress precision exhaustion");
        expect_true(facts,"actual constrained output, residual, Limit verdict and successful progress stay truthful");
        expect_true(relative,"translated reference matches zero-origin within explicit encoded precision envelope");
        std::printf("TRANSLATION q0=%.17g dt_ms=%d travel=%.17g outputs=%d limited=%d max_frame_error_m=%.17g max_residual_m=%.17g max_budget_m=%.17g max_fraction=%.17g completed=%d precision_refused=%d facts=%d\n",
            origin,ms,travel,steps,limited,maxError,maxResidual,maxBudget,maxFraction,int(completed),int(budgetExhausted),int(relative && facts));
    }
    std::printf("TRANSLATION_TOTAL completed=%d precision_refused=%d\n",translatedCompleted,translatedRefused);
    // 真实超限注入：不改限值；轻微但可分辨的加速度超限也不能被ULP包络吞掉。
    for(double origin : {0.0,0.01,-0.01,1.0,-1.0}) for(int ms : {5,10}) for(double multiplier : {1.00001,1.00000001}) {
        Rig r(true,false,origin,DurationNs::from_ms(ms));auto malformed=r.player.segment();
        malformed.knots[0].a.v *= multiplier;r.player.load(malformed);r.admit();r.feedback();
        expect_true(r.tick().isOk(),"first discrete step below original limit before injected excess becomes observable");
        const auto elapsed=r.player.elapsed();const auto previous=r.runtime.lastOutput();r.feedback();
        expect_true(r.tick().status==Status::Infeasible,"resolvable acceleration excess rejected, not numerical tolerance");
        const auto &t=r.runtime.lastTick();
        expect_true(t.numericScaleResidual.v>t.numericPositionBudget.v && !t.outputAttempted && r.axis.attempts==1 &&
            r.player.elapsed().ns==elapsed.ns && r.runtime.lastOutput().q.axisSlots[0].q.v==previous.q.axisSlots[0].q.v,
            "real excess cannot commit trial or erase prior successful output");
        std::printf("REAL_EXCESS q0=%.17g dt_ms=%d multiplier=%.17g scale_loss_m=%.17g budget_m=%.17g rejected=%d\n",origin,ms,multiplier,t.numericScaleResidual.v,t.numericPositionBudget.v,int(!t.outputAttempted));
    }
    for(int kind=0;kind<2;++kind) {
        Rig r;auto malformed=r.player.segment();
        if(kind)malformed.knots[0].q.v=2;else malformed.knots[0].v.v=0.02;
        r.player.load(malformed);r.admit();r.feedback();expect_true(r.tick().status==Status::Infeasible && r.axis.attempts==0,"position/velocity excess remains zero-apply rejection");
    }
    for(double origin : {1e8,-1e8,1e12,-1e12}) {
        Rig r(true,false,origin);r.admit();r.feedback();const auto result=r.tick();const auto &t=r.runtime.lastTick();
        expect_true(result.status==Status::Infeasible && t.numericBudgetFraction>1.0/4096 && !t.outputAttempted &&
            r.player.elapsed().ns==0 && r.runtime.lastOutput().q.count==0,"insufficient coordinate resolution explicitly refuses, never fake success/Hold");
        std::printf("RESOLUTION_REFUSAL q0=%.17g ulp_m=%.17g budget_fraction=%.17g reason=%s\n",origin,t.coordinateUlp.v,t.numericBudgetFraction,result.reason);
    }
    for(auto period : {DurationNs{1},DurationNs{10},DurationNs{100}}) {
        Rig r(true,false,0,period);r.admit();r.feedback();
        expect_true(r.tick().status==Status::Infeasible && !r.runtime.lastTick().outputAttempted && r.player.elapsed().ns==0,
            "extremely small dt below core numerical interval resolution rejected");
        std::printf("SMALL_DT_REFUSAL dt_ns=%lld reason=%s\n",static_cast<long long>(period.ns),r.runtime.lastTick().result.reason);
    }
    for(double invalid : {std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
        Rig r;auto malformed=r.player.segment();malformed.end.q.v=invalid;
        r.player.load(malformed);r.admit();r.feedback();expect_true(r.tick().status==Status::Infeasible && !r.runtime.lastTick().outputAttempted,"non-finite coordinate envelope rejects before apply");
    }
    std::printf("SYNTHETIC_ONLY source=%s allocations_in_cycle=%d no hardware/time-sync/physical-stop claim\n",SimulatedRuntime::source(),allocations);
    return test_summary("test_virtual_cycle");
}
