#include "experiment/ConfigManager.h"
#include "experiment/ExperimentRunner.h"
#include <QCoreApplication>
#include <QJsonDocument>
#include <QTemporaryFile>
#include "hal/ModbusRtuAdapter.h"
#include <iostream>
#include <cstdlib>
int main(int argc, char **argv) {
    QCoreApplication app(argc,argv);
    auto check=[](bool ok, const char *s) {
        if (!ok) { std::cerr<<"FAIL: "<<s<<'\n'; std::exit(1); }
        std::cout<<"PASS: "<<s<<'\n';
    };
    check(argc==2,"fixture argument");
    ConfigManager cfg;
    check(cfg.loadFromFile(argv[1]),"read-only profile loaded");
    ExperimentRunner runner(&cfg);
    int errors=0;
    QObject::connect(&runner,&ExperimentRunner::errorOccurred,[&](const QString &){++errors;});
    check(!runner.initialize(nullptr),"initialization rejected before adapter access");
    check(runner.motors().isEmpty() && !runner.loadCell() && runner.displacementSensors().isEmpty(),"no serial hardware created");
    runner.moveMotor(0,1,1);
    runner.syncMoveToPosition(1,1);
    runner.setMotorZero(); runner.setLoadCellZero(); runner.zeroDisplacementSensors();
    runner.startAutoExperiment(); runner.stopAllMotors(); runner.stopAutoAndReturn();
    runner.emergencyStopOnly(); runner.goHome(); runner.emergencyStop();
    check(errors==12,"all eleven legacy write/experiment entries rejected");
    check(!runner.prepareConfiguredMove(0,0,1).result.isOk(),"unverified configured move rejected");
    check(!runner.prepareConfiguredMove(2,0,1).result.isOk(),"unknown business axis rejected");
    runner.stopExperiment();
    check(QMetaObject::invokeMethod(&runner,"onEmergencyStopConfirmed",Qt::DirectConnection),"legacy delayed callback callable without hardware");
    check(errors==14,"stop and delayed callback also fail closed");
    check(runner.state()==ExperimentState::Idle,"runner remains idle");
    ModbusRtuAdapter adapter;
    check(!adapter.connectToDevice(cfg.serialPortConfig(),cfg.modbusConfig()),"physical serial entry disabled before client creation");
    // 全部机械数值均为TEST_SIMULATION，绝不修改fixture或现场配置。
    auto root=cfg.hardwareInventory().document;
    auto axes=root.value("axes").toArray();auto axis=axes[0].toObject();
    axis["deviceId"]=root["ethercat"].toObject()["devices"].toArray()[0].toObject()["id"];
    axis["conversionVerified"]=true;axis["applicationBindingVerified"]=true;
    axis["countsPerMm"]=1000;axis["originCounts"]=0;axis["inwardSign"]=1;
    axis["planning"]=QJsonObject{{"kind","s_curve"},{"coordinateUnit","mm"},
        {"vmax",2},{"amax",4},{"jmax",16},{"positionMin",-10},{"positionMax",10},{"limitsVerified",true}};
    axes[0]=axis;root["axes"]=axes;
    QTemporaryFile temporary;check(temporary.open(),"open simulated configuration");
    temporary.write(QJsonDocument(root).toJson());temporary.flush();
    check(cfg.loadFromFile(temporary.fileName()),"load TEST_SIMULATION mechanics");
    const auto planned=runner.prepareConfiguredMove(0,0,1);
    check(planned.result.isOk(),"business millimetre intent reaches configured core planner");
    check(std::abs(planned.segment.limitsUsed.vmax.v-0.002)<1e-12,"configured velocity reaches core in SI");
    check(std::abs(planned.segment.limitsUsed.jmax.v-0.016)<1e-12,"configured jerk reaches core in SI");
    runner.moveMotor(0,1,65535);
    check(errors==15 && runner.state()==ExperimentState::Idle,"successful planning never enables execution or legacy speed override");
    std::cout<<"All read-only runner checks passed\n";
}
