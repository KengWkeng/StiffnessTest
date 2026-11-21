// 调用原GUI实际连接的Runner命令和诊断Controller/worker；不创建窗口或外部进程。
#include "experiment/ConfigManager.h"
#include "experiment/ExperimentRunner.h"
#include "config/ConfigurationDocument.h"
#include "diagnostics/DiagnosticController.h"
#include <QCoreApplication>
#include <QEventLoop>
#include <QDir>
#include <QFile>
#include <QTimer>
#include <QUuid>
#include <cmath>
#include <iostream>
#include <cstdlib>
#define CHECK(x) do {if(!(x)){std::cerr<<"FAIL "<<__LINE__<<" "<<#x<<'\n';std::exit(1);} }while(0)
static bool until(const std::function<bool()> &done,int ms=8000) {
    if(done())return true;QEventLoop loop;QTimer poll,guard;
    poll.setInterval(2);guard.setSingleShot(true);
    QObject::connect(&poll,&QTimer::timeout,&loop,[&]{if(done())loop.quit();});
    QObject::connect(&guard,&QTimer::timeout,&loop,&QEventLoop::quit);
    poll.start();guard.start(ms);loop.exec();return done();
}
static QByteArray read(const QString &path){QFile f(path);CHECK(f.open(QIODevice::ReadOnly));return f.readAll();}
int main(int argc,char **argv) {
    CHECK(argc==3);
    const QString dir=QString::fromLocal8Bit(argv[2])+"/run-"+QUuid::createUuid().toString(QUuid::WithoutBraces);
    CHECK(QDir().mkpath(dir));qputenv("XDG_DATA_HOME",(dir+"/data").toUtf8());
    QCoreApplication app(argc,argv);app.setApplicationName("basic-gui-paths");
    QString path;
    {
        ConfigManager config;CHECK(config.loadFromFile(QString::fromLocal8Bit(argv[1])));
        ExperimentRunner runner(&config);int errors=0,physicalPositions=0,refs=0;double q=0;bool connected=false;
        QObject::connect(&runner,&ExperimentRunner::errorOccurred,[&](const QString &){++errors;});
        QObject::connect(&runner,&ExperimentRunner::motorPositionUpdated,[&]{++physicalPositions;});
        QObject::connect(&runner,&ExperimentRunner::simulationEvent,[&](const QString &s){if(s.contains("已连接"))connected=true;});
        QObject::connect(&runner,&ExperimentRunner::simulationReferenceUpdated,[&](int,double v,const QString &){++refs;q=v;});
        runner.moveMotor(0,.5,100);CHECK(errors==1 && !runner.guiSimulationBusy());
        CHECK(runner.activateGuiSimulation());CHECK(until([&]{return connected;}));path=runner.simulationLogPath();
        runner.moveMotor(0,.5,65535);CHECK(runner.guiSimulationBusy());
        CHECK(runner.lastSimulationResult().simulatedEndpointsMm.isEmpty());
        CHECK(until([&]{return refs>5;}));CHECK(q>0 && q<.5);
        CHECK(until([&]{return !runner.guiSimulationBusy();}));
        auto r=runner.lastSimulationResult();CHECK(r.state==motion::CommandState::Completed);
        CHECK(std::abs(q-.5)<1e-9 && r.simulatedEndpointsMm.size()==1);
        CHECK(std::abs(r.trajectories[0].limitsUsed.vmax.v-.002)<1e-12);
        CHECK(!r.hardwareFeedbackValid && physicalPositions==0 && runner.motors().isEmpty());
        CHECK(runner.state()==ExperimentState::Idle && !runner.isZeroSet());
        const int before=errors;
        runner.moveMotor(1,1,0);runner.syncMoveToPosition(1,0);runner.startAutoExperiment();
        CHECK(errors==before+3 && !runner.guiSimulationBusy());
        refs=0;runner.moveMotor(0,-.25,0);CHECK(until([&]{return !runner.guiSimulationBusy();}));
        CHECK(runner.lastSimulationResult().state==motion::CommandState::Completed && std::abs(q+.25)<1e-9);
        runner.moveMotor(0,100,0);CHECK(!runner.guiSimulationBusy() && !runner.lastSimulationResult().result.isOk());
        refs=0;runner.moveMotor(0,2,0);CHECK(until([&]{return refs>8;}));
        runner.emergencyStopOnly();
        CHECK(until([&]{return runner.lastSimulationResult().state==motion::CommandState::Stopping;}));
        const double frozen=q;
        CHECK(until([&]{return !runner.guiSimulationBusy();}));
        r=runner.lastSimulationResult();CHECK(r.state==motion::CommandState::Faulted);
        CHECK(std::abs(q-frozen)<1e-12 && r.simulatedEndpointsMm.isEmpty() && !r.hardwareFeedbackValid);
        runner.moveMotor(0,1,0);CHECK(!runner.guiSimulationBusy() && !runner.lastSimulationResult().result.isOk());
        runner.deactivateGuiSimulation();CHECK(!runner.guiSimulationEnabled());
    } // 析构等待后台队列，文件必须包含实际逐拍和最终结果。
    const auto mainLog=read(path);CHECK(mainLog.contains("逐拍输出参考") && mainLog.contains("参考轨迹逐拍输出完成") && mainLog.contains("hardwareFeedbackValid=false"));
    // 后台路径不可写必须关闭虚拟装配，不能把busy永远挂住或无日志继续输出。
    app.setApplicationName("blocked-log");
    {QFile blocker(dir+"/data/blocked-log");CHECK(blocker.open(QIODevice::WriteOnly|QIODevice::NewOnly));}
    {
        ConfigManager config;CHECK(config.loadFromFile(QString::fromLocal8Bit(argv[1])));
        ExperimentRunner runner(&config);bool refused=false;
        QObject::connect(&runner,&ExperimentRunner::errorOccurred,[&](const QString &s){if(s.contains("日志不可写"))refused=true;});
        CHECK(runner.activateGuiSimulation());CHECK(until([&]{return refused;}));
        CHECK(!runner.guiSimulationEnabled() && !runner.guiSimulationBusy());
    }
    QString error;ConfigurationDocument document;CHECK(document.load(QString::fromLocal8Bit(argv[1]),error));
    const auto csv=dir+"/two-synthetic.csv",events=dir+"/diagnostic-events.log";
    DiagnosticController controller(events);CHECK(until([&]{return controller.isLogReady();}));
    int samples=0;QMap<QString,QVector<double>> values;
    QObject::connect(&controller,&DiagnosticController::sampleAvailable,[&](const raw_diagnostic::Sample &s){
        CHECK(s.transportSource=="TEST_SIMULATION" && s.readSuccess && s.raw.has_value());
        values[s.channel.rawType].append(*s.raw);++samples;
    });
    CHECK(controller.start(&document,csv,error));CHECK(until([&]{return samples>=8;}));
    CHECK(values["int16"].size()>=3 && values["float32"].size()>=3);
    CHECK(values["int16"][0]!=values["int16"][2] && values["float32"][0]!=values["float32"][2]);
    // 没有任何日志窗订阅者；后台CSV/事件照常持续增长。
    CHECK(read(csv).contains("TEST_SIMULATION"));controller.stop();CHECK(until([&]{return !controller.isRunning();}));
    CHECK(controller.shutdownAndWait());
    const auto data=read(csv);CHECK(data.contains("float32") && data.contains("int16") && data.contains("newtons"));
    CHECK(data.contains("\"unknown\",\"\",\"false\",\"TEST_SIMULATION\""));
    CHECK(read(events).contains("TEST_SIMULATION"));
    CHECK(controller.lifetimeEvidence()->destroyedCount==1 && controller.lifetimeEvidence()->worker.isNull());
    std::cout<<"PASS actual GUI-connected Runner slots + default diagnostic worker -> result/CSV/events; no windows/hardware\nARTIFACTS "<<dir.toStdString()<<"\nMAIN_LOG "<<path.toStdString()<<'\n';
}
