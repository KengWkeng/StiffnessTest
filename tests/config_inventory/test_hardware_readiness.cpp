#include "experiment/HardwareReadiness.h"
#include <QCoreApplication>
#include <QFile>
#include <QJsonDocument>
#include <iostream>
#include <cstdlib>
#include <limits>

int total=0;
void check(bool b,const char *label) { ++total; if(!b){std::cerr<<"FAIL: "<<label<<'\n';std::exit(1);} std::cout<<"PASS: "<<label<<'\n'; }
QJsonObject patch(QJsonObject root,const char *array,int i,const char *key,QJsonValue value) {
    auto a=root.value(array).toArray(); auto o=a[i].toObject();o[key]=value;a[i]=o;root[array]=a;return root;
}
int main(int argc,char **argv) {
    QCoreApplication app(argc,argv); check(argc==2,"fixture path");
    QFile file(argv[1]);check(file.open(QIODevice::ReadOnly),"open observed inventory");
    const auto base=QJsonDocument::fromJson(file.readAll()).object();
    HardwareInventory inventory;QString error;
    check(HardwareInventory::parse(base,inventory,error),"observed version2 parses");
    auto ready=assessHardwareReadiness(inventory);
    check(ready.inventoryReadable && !ready.dualAxisConfigurationReady && !ready.dualAxisMeasurementReady && !ready.motionReady,"bench incomplete and never motion ready");
    const auto actualDevices=base.value("ethercat").toObject().value("devices").toArray();
    check(hardwareDeviceState(actualDevices[0].toObject(),{})==HardwareDeviceState::Unverified,"historical presence is not live online state");
    check(hardwareDeviceState(actualDevices[1].toObject(),{})==HardwareDeviceState::Disabled,"future servo explicitly disabled");
    auto forged=base;auto observed=forged["observation"].toObject();observed["cyclicFeedbackValid"]=true;forged["observation"]=observed;
    check(!HardwareInventory::parse(forged,inventory,error),"profile cannot forge live validity");

    // 以下全部为示例测试数据，不是台架参数；不得写回现场配置。
    auto complete=base;auto ec=complete["ethercat"].toObject();auto ds=ec["devices"].toArray();
    auto future=ds[0].toObject();future["id"]="servo_future";auto match=future["match"].toObject();match["position"]=2;
    future["match"]=match;future["expectedPresent"]=true;future["enabled"]=true;ds[1]=future;ec["devices"]=ds;complete["ethercat"]=ec;
    for(int i=0;i<2;++i) {
        auto axes=complete["axes"].toArray();auto a=axes[i].toObject();
        a["enabled"]=true;a["deviceId"]=i==0?"servo_present":"servo_future";a["pdoVerified"]=true;
        a["conversionVerified"]=true;a["applicationBindingVerified"]=true;a["countsPerMm"]=100.;a["originCounts"]=100.;a["inwardSign"]=-1;
        axes[i]=a;complete["axes"]=axes;
        auto forces=complete["forceInputs"].toArray();auto f=forces[i].toObject();
        f["enabled"]=true;f["channelIndex"]=i;f["pdoVerified"]=true;f["wiringVerified"]=true;f["rawType"]="int16";
        f["pdoEntry"]=QJsonObject{{"index","0x6000"},{"subIndex",i+1},{"bitLength",16}};
        f["calibration"]=QJsonObject{{"verified",true},
            {"rawToElectrical",QJsonObject{{"unit","V"},{"scale",0.001},{"offset",1.},{"rawMin",-32768.},{"rawMax",32767.}}},
            {"electricalToForce",QJsonObject{{"gainNPerUnit",100.},{"zeroElectrical",1.},{"electricalMin",-10.},{"electricalMax",10.}}}};
        forces[i]=f;complete["forceInputs"]=forces;
    }
    check(HardwareInventory::parse(complete,inventory,error),"example-only complete fixture parses");
    ready=assessHardwareReadiness(inventory);
    check(ready.dualAxisConfigurationReady && !ready.dualAxisMeasurementReady && !ready.motionReady,"complete config still needs actual runtime");
    HardwareRuntimeSnapshot live;live.attached=true;live.scanComplete=true;live.nowNs=1000;live.maximumAgeNs=200;
    for(const auto &d:ds)live.devices.insert(d.toObject()["id"].toString(),{true,true,true});
    for(const auto &id:{"axis_left","axis_right"})live.axisSamples.insert(id,{true,900,7,true});
    for(const auto &id:{"force_left","force_right"})live.forceSamples.insert(id,{true,900,7,true});
    ready=assessHardwareReadiness(inventory,live);
    check(ready.dualAxisMeasurementReady && !ready.motionReady,"example fresh dual measurement still cannot authorize motion");
    {auto r=live;r.devices.remove("servo_future");check(!assessHardwareReadiness(inventory,r).dualAxisMeasurementReady,"missing second axis blocks dual measurement");}
    {auto r=live;r.devices["servo_present"].identityMatched=false;check(!assessHardwareReadiness(inventory,r).dualAxisMeasurementReady,"identity mismatch blocks");}
    {auto r=live;r.devices["force_ai"].workingCounterValid=false;check(!assessHardwareReadiness(inventory,r).dualAxisMeasurementReady,"invalid WKC blocks");}
    {auto r=live;r.scanComplete=false;check(!assessHardwareReadiness(inventory,r).dualAxisMeasurementReady,"partial scan blocks");}
    {auto r=live;r.axisSamples["axis_left"].receiveTimeNs=0;check(!assessHardwareReadiness(inventory,r).dualAxisMeasurementReady,"stale encoder blocks");}
    {auto r=live;r.forceSamples["force_left"].sequenceAdvancing=false;check(!assessHardwareReadiness(inventory,r).dualAxisMeasurementReady,"repeated force sequence blocks");}
    {auto r=live;r.forceSamples["force_left"].receiveTimeNs=1100;check(!assessHardwareReadiness(inventory,r).dualAxisMeasurementReady,"future sample timestamp blocks");}
    {auto r=live;r.maximumAgeNs=0;check(!assessHardwareReadiness(inventory,r).dualAxisMeasurementReady,"no invented freshness threshold");}
    {auto r=live;r.forceSamples["force_right"].valid=false;check(!assessHardwareReadiness(inventory,r).dualAxisMeasurementReady,"invalid force feedback blocks");}
    {auto r=live;r.devices.remove("servo_present");r.scanComplete=false;check(hardwareDeviceState(ds[0].toObject(),r)==HardwareDeviceState::Unverified,"partial scan unknown is not confirmed missing");r.scanComplete=true;check(hardwareDeviceState(ds[0].toObject(),r)==HardwareDeviceState::Missing,"complete scan missing state");}

    const auto force=complete["forceInputs"].toArray()[0].toObject();
    double electrical=99,newtons=99,mm=99;
    check(hardware_config::forceFromRaw(force,1000,true,electrical,newtons) && std::abs(electrical-2)<1e-9 && std::abs(newtons-100)<1e-9,"example raw to volts to newtons");
    check(!hardware_config::forceFromRaw(force,1000,false,electrical,newtons) && std::isnan(electrical) && std::isnan(newtons),"invalid sample clears both force outputs");
    check(!hardware_config::forceFromRaw(force,100000,true,electrical,newtons),"raw range exceeded is invalid");
    check(!hardware_config::forceFromRaw(force,15000,true,electrical,newtons),"electrical range exceeded is invalid");
    check(!hardware_config::forceFromRaw(force,std::numeric_limits<double>::quiet_NaN(),true,electrical,newtons),"NaN raw is invalid");
    auto negative=force;auto c=negative["calibration"].toObject();auto f=c["electricalToForce"].toObject();f["gainNPerUnit"]=-100.;c["electricalToForce"]=f;negative["calibration"]=c;
    check(hardware_config::forceFromRaw(negative,1000,true,electrical,newtons) && newtons==-100.,"explicit negative force direction supported");
    auto ma=force;c=ma["calibration"].toObject();auto e=c["rawToElectrical"].toObject();e["unit"]="mA";c["rawToElectrical"]=e;ma["calibration"]=c;
    check(hardware_config::forceFromRaw(ma,1000,true,electrical,newtons) && newtons==100.,"explicit milliamp calibration supported");
    check(!hardware_config::forceFromRaw(base["forceInputs"].toArray()[0].toObject(),0,true,electrical,newtons),"observed PREOP zero cannot become calibrated force");
    const auto axis=complete["axes"].toArray()[0].toObject();
    check(hardware_config::positionFromCounts(axis,300,true,mm) && mm==-2.,"example encoder origin scale inward sign");
    check(!hardware_config::positionFromCounts(axis,300,false,mm) && std::isnan(mm),"invalid encoder clears prior mm");
    check(!hardware_config::positionFromCounts(base["axes"].toArray()[0].toObject(),0,true,mm),"unbound real axis does not become zero mm");
    auto bad=complete;auto feedbackMappings=bad["forceInputs"].toArray();auto sf=feedbackMappings[0].toObject();c=sf["calibration"].toObject();e=c["rawToElectrical"].toObject();e["unit"]="VmACh";c["rawToElectrical"]=e;sf["calibration"]=c;feedbackMappings[0]=sf;bad["forceInputs"]=feedbackMappings;
    check(!HardwareInventory::parse(bad,inventory,error),"object name not accepted as electrical unit");
    bad=patch(complete,"forceInputs",0,"scaleNPerCount",1.);
    check(!HardwareInventory::parse(bad,inventory,error),"direct and staged force calibration cannot mix");
    bad=patch(complete,"axes",0,"countsPerMm",QJsonValue::Null);
    check(!HardwareInventory::parse(bad,inventory,error),"verified encoder cannot omit conversion");
    bad=patch(complete,"forceInputs",0,"channelIndex",QJsonValue::Null);
    check(!HardwareInventory::parse(bad,inventory,error),"verified wiring cannot omit channel");
    bad=patch(complete,"forceInputs",0,"pdoEntry",QJsonObject{{"index","0x6000"},{"subIndex",1},{"bitLength",32}});
    check(!HardwareInventory::parse(bad,inventory,error),"PDO bit width must match int16");
    auto v1=base;v1["schemaVersion"]=1;check(HardwareInventory::parse(v1,inventory,error),"version1 inventory import remains accepted");
    check(!assessHardwareReadiness(inventory,live).dualAxisConfigurationReady,"version1 cannot accidentally grant new readiness");
    std::cout<<"All "<<total<<" readiness/calibration checks passed\n";
}
