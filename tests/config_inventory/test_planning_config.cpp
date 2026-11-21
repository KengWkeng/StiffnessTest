// All numerical values in this test are TEST-ONLY, not a hardware profile.
#include "experiment/ConfiguredMotionPlanning.h"
#include "experiment/ConfigManager.h"
#include <QCoreApplication>
#include <QJsonDocument>
#include <QFile>
#include <QTemporaryFile>
#include <iostream>
#include <cstdlib>
int count=0;
#define CHECK(x) do {++count;if (!(x)) {std::cerr<<"FAIL "<<__LINE__<<": "<<#x<<"\n";std::exit(1);}} while(0)
int main(int argc,char **argv) {
    QCoreApplication app(argc,argv);QFile f(argv[1]);CHECK(f.open(QIODevice::ReadOnly));
    const auto original=QJsonDocument::fromJson(f.readAll()).object();
    auto root=original; HardwareInventory inv;QString error;
    CHECK(HardwareInventory::parse(root,inv,error));
    CHECK(!ConfiguredMotionPlanning::prepare(inv,"axis_left",0,1).result.isOk());
    auto axes=root.value("axes").toArray();auto axis=axes[0].toObject();
    axis["deviceId"]="servo_present";axis["conversionVerified"]=true;axis["applicationBindingVerified"]=true;
    axis["countsPerMm"]=1000;axis["originCounts"]=100;axis["inwardSign"]=-1;
    QJsonObject p{{"kind","s_curve"},{"coordinateUnit","encoder_count"},{"vmax",2000},{"amax",4000},{"jmax",16000},
        {"positionMin",-10000},{"positionMax",10000},{"limitsVerified",true}};
    auto update=[&]{axis["planning"]=p;axes[0]=axis;root["axes"]=axes;CHECK(HardwareInventory::parse(root,inv,error));};
    update();
    auto r=ConfiguredMotionPlanning::prepare(inv,"axis_left",100,-900);
    CHECK(r.result.isOk());CHECK(std::abs(r.segment.start.q.v)<1e-12);CHECK(std::abs(r.segment.end.q.v-0.001)<1e-12);
    CHECK(std::abs(r.segment.limitsUsed.vmax.v-0.002)<1e-12);
    CHECK(std::abs(r.segment.limitsUsed.amax.v-0.004)<1e-12);
    CHECK(std::abs(r.segment.limitsUsed.jmax.v-0.016)<1e-12);
    CHECK(r.segment.limitsUsed.qMin.v<r.segment.limitsUsed.qMax.v);
    const auto business = ConfiguredMotionPlanning::prepareMillimetres(inv,"axis_left",0,1);
    CHECK(business.result.isOk());
    CHECK(std::abs(business.segment.end.q.v-r.segment.end.q.v)<1e-12);
    CHECK(business.segment.duration.ns==r.segment.duration.ns);
    CHECK(!ConfiguredMotionPlanning::prepareMillimetres(inv,"axis_left",0,std::numeric_limits<double>::infinity()).result.isOk());
    for (int i=0;i<=1000;++i) {
        const auto s=motion::sampleTrajectory(r.segment,motion::DurationNs{r.segment.duration.ns*i/1000});
        CHECK(std::abs(s.v.v)<=0.002+1e-10);CHECK(std::abs(s.a.v)<=0.004+1e-10);CHECK(std::abs(s.j.v)<=0.016+1e-10);
    }
    CHECK(!ConfiguredMotionPlanning::prepare(inv,"axis_left",100,20000).result.isOk());
    p["coordinateUnit"]="mm";p["vmax"]=2;p["amax"]=4;p["jmax"]=16;p["positionMin"]=-10;p["positionMax"]=10;update();
    auto mm=ConfiguredMotionPlanning::prepare(inv,"axis_left",0,1);CHECK(mm.result.isOk());
    CHECK(std::abs(mm.segment.duration.ns-r.segment.duration.ns)<=1);
    CHECK(std::abs(mm.segment.end.q.v-r.segment.end.q.v)<1e-12);
    p["jmax"]=QJsonValue::Null;update();CHECK(!ConfiguredMotionPlanning::prepare(inv,"axis_left",0,1).result.isOk());
    p["kind"]="trapezoid";update();CHECK(ConfiguredMotionPlanning::prepare(inv,"axis_left",0,1).result.isOk());
    p["limitsVerified"]=false;update();CHECK(!ConfiguredMotionPlanning::prepare(inv,"axis_left",0,1).result.isOk());p["limitsVerified"]=true;
    for (const auto &k:{"countsPerMm","originCounts","inwardSign"}) {
        const auto save=axis.value(k);axis[k]=QJsonValue::Null;axis["conversionVerified"]=false;update();
        CHECK(!ConfiguredMotionPlanning::prepare(inv,"axis_left",0,1).result.isOk());axis[k]=save;axis["conversionVerified"]=true;
    }
    axis["applicationBindingVerified"]=false;update();CHECK(!ConfiguredMotionPlanning::prepare(inv,"axis_left",0,1).result.isOk());axis["applicationBindingVerified"]=true;
    for (double invalid:{0.0,-1.0,std::numeric_limits<double>::infinity()}) {
        const auto save=p.value("vmax");p["vmax"]=invalid;axis["planning"]=p;axes[0]=axis;root["axes"]=axes;
        CHECK(!HardwareInventory::parse(root,inv,error));p["vmax"]=save;
    }
    update();QTemporaryFile config;CHECK(config.open());config.write(QJsonDocument(root).toJson());config.flush();
    ConfigManager manager;CHECK(manager.loadFromFile(config.fileName()));
    CHECK(ConfiguredMotionPlanning::prepare(manager.hardwareInventory(),"axis_left",0,1).result.isOk());
    CHECK(manager.loadFromFile(config.fileName())); // 配置锁交由独立工具控制器管理，业务配置类不持有调试状态。
    // Actual observed migration fields must not grant runtime readiness, including nested arrays.
    for (const auto &area:{"fieldObservation","observation"}) {
        for (const auto &key:{"runtimeFeedbackValid","dualAxisReady","motionReady","measurementReady","runtimeSampleValid","cyclicFeedbackValid"}) {
            auto forged=original;auto o=forged.value(area).toObject();o[key]=true;forged[area]=o;
            CHECK(!HardwareInventory::parse(forged,inv,error));
        }
    }
    auto forged=original;auto ec=forged.value("ethercat").toObject();auto devices=ec.value("devices").toArray();auto device=devices[0].toObject();
    auto obs=device.value("observation").toObject();obs["nested"]=QJsonArray{QJsonObject{{"motionReady",true}}};device["observation"]=obs;
    devices[0]=device;ec["devices"]=devices;forged["ethercat"]=ec;CHECK(!HardwareInventory::parse(forged,inv,error));
    auto v1=original;v1["schemaVersion"]=1;CHECK(HardwareInventory::parse(v1,inv,error));
    CHECK(!ConfiguredMotionPlanning::prepare(inv,"axis_left",0,1).result.isOk());
    std::cout<<count<<" planning assertions passed (TEST-ONLY; no runtime)\n";
}
