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
    std::cout<<checks<<" simulated business assertions passed; no physical feedback or execution\n";
}
