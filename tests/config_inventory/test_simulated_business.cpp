// 仅TEST_SIMULATION合成机械配置和起点，不创建或连接任何设备。
#include "experiment/ExperimentRunner.h"
#include "experiment/ConfigManager.h"
#include <QCoreApplication>
#include <QJsonDocument>
#include <QTemporaryFile>
#include <cstdlib>
#include <iostream>
static int checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { std::cerr << "FAIL " << __LINE__ << ": " << #x << '\n'; std::exit(1); } } while (0)
static bool load(ConfigManager &config, const QJsonObject &root)
{
    QTemporaryFile file; CHECK(file.open());
    const auto bytes=QJsonDocument(root).toJson(); CHECK(file.write(bytes)==bytes.size()); CHECK(file.flush());
    return config.loadFromFile(file.fileName());
}
int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    CHECK(argc==2);
    QFile input(argv[1]); CHECK(input.open(QIODevice::ReadOnly));
    const auto observed=QJsonDocument::fromJson(input.readAll()).object();
    ConfigManager config; CHECK(load(config,observed));
    ExperimentRunner runner(&config);
    int results=0,feedback=0;
    QObject::connect(&runner,&ExperimentRunner::errorOccurred,[&](const QString &text){
        std::cout<<"EXPECTED_OFFLINE_STATUS "<<text.toStdString()<<'\n';
    });
    QObject::connect(&runner,&ExperimentRunner::simulationCommandResult,[&](const OfflineMotionResult &r){
        std::cout<<"SOFTWARE_RESULT source="<<r.source.toStdString()<<" id="<<r.commandId.value
                 <<" state="<<int(r.state)<<" hardwareFeedbackValid="<<r.hardwareFeedbackValid
                 <<" synchronizedTiming="<<r.synchronizedTiming<<'\n';
    });
    QObject::connect(&runner,&ExperimentRunner::simulationCommandResult,[&](const OfflineMotionResult &){++results;});
    QObject::connect(&runner,&ExperimentRunner::motorPositionUpdated,[&](int,double){++feedback;});
    QObject::connect(&runner,&ExperimentRunner::loadCellUpdated,[&](double,double,double,double){++feedback;});
    CHECK(!runner.setSimulationStartPositions({{0,0}}));
    runner.moveMotor(0,1,65535); CHECK(results==0);
    runner.selectOfflineMotionMode(OfflineMotionMode::ExplicitSimulation);
    runner.moveMotor(0,1,65535);
    CHECK(runner.lastSimulationResult().state==motion::CommandState::Rejected);
    CHECK(runner.lastSimulationResult().source=="TEST_SIMULATION");
    CHECK(runner.setSimulationStartPositions({{0,0}}));
    runner.moveMotor(0,1,65535); // 现场机械缺项不能用模拟起点掩盖。
    CHECK(!runner.lastSimulationResult().result.isOk());

    auto root=observed; root["profileName"]="TEST_SIMULATION ONLY";
    auto axes=root["axes"].toArray();const auto devices=root["ethercat"].toObject()["devices"].toArray();
    for(int i=0;i<2;++i) {
        auto axis=axes[i].toObject();axis["deviceId"]=devices[i].toObject()["id"];
        axis["conversionVerified"]=true;axis["applicationBindingVerified"]=true;
        axis["countsPerMm"]=1000;axis["originCounts"]=100;axis["inwardSign"]=i==0?-1:1;
        axis["planning"]=QJsonObject{{"kind","s_curve"},{"coordinateUnit","mm"},{"vmax",2},
            {"amax",4},{"jmax",16},{"positionMin",-10},{"positionMax",10},{"limitsVerified",true}};
        axes[i]=axis;
    }
    root["axes"]=axes;CHECK(load(config,root));
    runner.moveMotor(0,1,1);CHECK(!runner.lastSimulationResult().result.isOk()); // 上次起点已消费。
    CHECK(runner.setSimulationStartPositions({{0,0}}));
    runner.moveMotor(0,1,65535);
    auto accepted=runner.lastSimulationResult();
    CHECK(accepted.result.isOk() && accepted.state==motion::CommandState::Accepted);
    CHECK(accepted.commandId.value>0 && !accepted.configurationSha256.isEmpty());
    CHECK(accepted.trajectories.size()==1 && accepted.simulatedEndpointsMm.isEmpty());
    CHECK(std::abs(accepted.trajectories[0].limitsUsed.vmax.v-0.002)<1e-12);
    CHECK(std::abs(accepted.trajectories[0].limitsUsed.jmax.v-0.016)<1e-12);
    auto completed=runner.completeSimulatedMove();
    CHECK(completed.result.isOk() && completed.state==motion::CommandState::Completed);
    CHECK(completed.commandId==accepted.commandId);
    CHECK(std::abs(completed.simulatedEndpointsMm[0]-1)<1e-10);
    CHECK(!completed.hardwareFeedbackValid && feedback==0);
    CHECK(!runner.completeSimulatedMove().result.isOk());
    CHECK(!config.hardwareReadiness().motionReady);
    CHECK(runner.state()==ExperimentState::Idle && runner.motors().isEmpty());
    runner.moveMotor(0,2,1);CHECK(!runner.lastSimulationResult().result.isOk());
    CHECK(!runner.setSimulationStartPositions({{0,std::numeric_limits<double>::quiet_NaN()}}));

    CHECK(runner.setSimulationStartPositions({{0,0}}));
    runner.syncMoveToPosition(1,1);CHECK(!runner.lastSimulationResult().result.isOk()); // 不得半组提交。
    CHECK(runner.setSimulationStartPositions({{0,0},{1,0}}));
    runner.syncMoveToPosition(1,65535);accepted=runner.lastSimulationResult();
    CHECK(accepted.result.isOk() && accepted.trajectories.size()==2 && !accepted.synchronizedTiming);
    CHECK(accepted.commandId.value==completed.commandId.value+1);
    runner.stopAllMotors();
    CHECK(runner.lastSimulationResult().state==motion::CommandState::Cancelled);
    CHECK(runner.lastSimulationResult().commandId==accepted.commandId);
    CHECK(!runner.completeSimulatedMove().result.isOk());

    // 缺限值的合法模板可读，但不允许准备或提交模拟命令。
    auto missing=root;auto missingAxes=axes;auto missingAxis=missingAxes[0].toObject();
    auto limits=missingAxis["planning"].toObject();limits["vmax"]=QJsonValue::Null;limits["limitsVerified"]=false;
    missingAxis["planning"]=limits;missingAxes[0]=missingAxis;missing["axes"]=missingAxes;
    CHECK(load(config,missing));CHECK(runner.setSimulationStartPositions({{0,0}}));
    runner.moveMotor(0,1,1);CHECK(!runner.lastSimulationResult().result.isOk());
    CHECK(runner.lastSimulationResult().commandId.value==0);
    CHECK(load(config,root));CHECK(runner.setSimulationStartPositions({{0,0}}));
    runner.moveMotor(0,20,1);CHECK(!runner.lastSimulationResult().result.isOk());

    CHECK(runner.setSimulationStartPositions({{0,0}}));runner.moveMotor(0,1,1);
    auto changed=root;changed["profileName"]="TEST_SIMULATION CHANGED";
    CHECK(load(config,changed));
    const auto changedResult=runner.completeSimulatedMove();
    CHECK(!changedResult.result.isOk() && changedResult.state==motion::CommandState::Cancelled); // 保留旧票据ID。
    CHECK(changedResult.commandId.value>0);
    CHECK(runner.setSimulationStartPositions({{0,0}}));CHECK(load(config,root));
    runner.moveMotor(0,1,1);CHECK(!runner.lastSimulationResult().result.isOk()); // 起点快照过期。
    CHECK(runner.setSimulationStartPositions({{0,0}}));runner.moveMotor(0,1,1);
    runner.selectOfflineMotionMode(OfflineMotionMode::Disabled);
    CHECK(runner.lastSimulationResult().state==motion::CommandState::Cancelled);
    CHECK(!runner.setSimulationStartPositions({{0,0}}));
    CHECK(feedback==0 && runner.state()==ExperimentState::Idle);
    CHECK(load(config,QJsonObject{}));
    runner.selectOfflineMotionMode(OfflineMotionMode::ExplicitSimulation);
    CHECK(!runner.setSimulationStartPositions({{0,0}}));
    runner.moveMotor(0,1,1);CHECK(!runner.lastSimulationResult().result.isOk());
    // 复现并修复：Accepted期间误提交不能吃掉明确提供给下一命令的起点。
    HardwareInventory inv;QString parseError;CHECK(HardwareInventory::parse(root,inv,parseError));
    OfflineMotionBackend backend;backend.selectMode(OfflineMotionMode::ExplicitSimulation);
    CHECK(backend.setStarts(inv,{{0,0}}));CHECK(backend.submit(inv,{0},1).result.isOk());
    CHECK(backend.setStarts(inv,{{0,0.25}}));CHECK(!backend.submit(inv,{0},2).result.isOk());
    CHECK(backend.completeSimulation(inv).result.isOk());
    auto preserved=backend.submit(inv,{0},2);CHECK(preserved.result.isOk());
    CHECK(std::abs(preserved.trajectories[0].start.q.v-0.00025)<1e-12);
    CHECK(backend.completeSimulation(inv).result.isOk());
    CHECK(backend.setStarts(inv,{{0,0}}));CHECK(!backend.submit(inv,{},1).result.isOk());
    CHECK(!backend.submit(inv,{0},1).result.isOk()); // 其它验证失败明确定义为消费起点。

    // 错误注入保持实际核心状态；不得先填终点再谎报Completed。
    CHECK(backend.setStarts(inv,{{0,0}}));CHECK(backend.submit(inv,{0},1).result.isOk());
    backend.injectTransitionFailureForTest(motion::CommandState::Completed);
    auto failed=backend.completeSimulation(inv);motion::CommandState actual;
    CHECK(!failed.result.isOk() && failed.state==motion::CommandState::Active && failed.simulatedEndpointsMm.isEmpty());
    CHECK(backend.coreStateForTest(&actual) && actual==failed.state);
    CHECK(!backend.rotateSimulationSession().isOk());
    CHECK(backend.completeSimulation(inv).state==motion::CommandState::Completed);
    CHECK(backend.setStarts(inv,{{0,0}}));CHECK(backend.submit(inv,{0},1).result.isOk());
    backend.injectTransitionFailureForTest(motion::CommandState::Active);
    failed=backend.completeSimulation(inv);
    CHECK(!failed.result.isOk() && failed.state==motion::CommandState::Accepted && failed.simulatedEndpointsMm.isEmpty());
    CHECK(backend.coreStateForTest(&actual) && actual==failed.state);
    CHECK(backend.completeSimulation(inv).result.isOk());
    CHECK(backend.setStarts(inv,{{0,0}}));CHECK(backend.submit(inv,{0},1).result.isOk());
    backend.injectTransitionFailureForTest(motion::CommandState::Completed);
    CHECK(!backend.completeSimulation(inv).result.isOk());
    const auto stopping=backend.cancel();
    CHECK(stopping.result.isOk() && stopping.state==motion::CommandState::Stopping);
    CHECK(backend.coreStateForTest(&actual) && actual==stopping.state);
    const auto stopped=backend.completeSimulation(inv);
    CHECK(stopped.result.isOk() && stopped.state==motion::CommandState::Completed && stopped.simulatedEndpointsMm.isEmpty());

    OfflineMotionBackend boundedBackend;boundedBackend.selectMode(OfflineMotionMode::ExplicitSimulation);
    quint64 lastId=0;
    for(int i=0;i<96;++i) {
        CHECK(boundedBackend.setStarts(inv,{{0,0},{1,0}}));
        auto ticket=boundedBackend.submit(inv,{0,1},1);
        if(i==32 || i==64) {
            CHECK(ticket.result.status==motion::Status::QueueFull && ticket.state==motion::CommandState::Rejected);
            CHECK(ticket.commandId.value==0 && ticket.trajectories.isEmpty());
            CHECK(boundedBackend.rotateSimulationSession().isOk());
            CHECK(!boundedBackend.submit(inv,{0,1},1).result.isOk()); // 满表失败与轮换都不保留旧起点。
            CHECK(boundedBackend.setStarts(inv,{{0,0},{1,0}}));ticket=boundedBackend.submit(inv,{0,1},1);
        }
        CHECK(ticket.result.isOk() && ticket.state==motion::CommandState::Accepted && ticket.commandId.value>lastId);
        lastId=ticket.commandId.value;
        CHECK(ticket.sessionEpoch.value==quint64(i/32+1));
        CHECK(boundedBackend.coreStateForTest(&actual) && actual==ticket.state);
        const auto done=boundedBackend.completeSimulation(inv);
        CHECK(done.result.isOk() && done.state==motion::CommandState::Completed && done.simulatedEndpointsMm.size()==2);
        CHECK(!done.hardwareFeedbackValid && boundedBackend.coreStateForTest(&actual) && actual==done.state);
    }
    std::cout<<"CAPACITY_EVIDENCE 96 dual-axis commands, explicit rotations at 33/65, no partial ticket or false feedback\n";

    std::cout<<checks<<" simulated business assertions passed; no physical feedback or execution\n";
}
