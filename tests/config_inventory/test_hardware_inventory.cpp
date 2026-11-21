#include "experiment/ConfigManager.h"
#include <QCoreApplication>
#include <QFile>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <iostream>
#include <cstdlib>

int count = 0;
void check(bool value, const char *label) {
    ++count;
    if (!value) { std::cerr << "FAIL: " << label << '\n'; std::exit(1); }
    std::cout << "PASS: " << label << '\n';
}
int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    check(argc == 2, "profile argument");
    QFile f(argv[1]); check(f.open(QIODevice::ReadOnly), "open bench profile");
    const auto base = QJsonDocument::fromJson(f.readAll()).object();
    HardwareInventory parsed;
    QString error;
    auto valid = [&](const QJsonObject &o) { return HardwareInventory::parse(o, parsed, error); };
    check(valid(base), "unresolved profile accepted for inventory only");
    for (const auto &key : {"motionEnabled", "autoEnable", "autoHome", "readOnly"}) {
        auto o = base; auto c = o["commissioning"].toObject(); c[key] = (QString(key) != "readOnly");
        o["commissioning"] = c; check(!valid(o), "unsafe commissioning flag rejected");
        c.remove(key); o["commissioning"] = c; check(!valid(o), "missing commissioning flag rejected");
    }
    {auto o=base; o["schemaVersion"]=99; check(!valid(o), "unknown version rejected");}
    {auto o=base; o["serialPort"]=QJsonObject{{"enabled",true}}; check(!valid(o), "serial disabled explicitly");}
    for(const auto &key : {"motors", "loadCell", "displacementSensors"}) {
        auto o=base; o[key]=QJsonObject{}; check(!valid(o), "legacy device mixing rejected");
    }
    auto mutateDevice = [&](int i, const QString &key, const QJsonValue &value) {
        auto o=base; auto ec=o["ethercat"].toObject(); auto ds=ec["devices"].toArray();
        auto d=ds[i].toObject(); d[key]=value; ds[i]=d; ec["devices"]=ds; o["ethercat"]=ec; return o;
    };
    check(!valid(mutateDevice(1,"id","servo_present")), "duplicate logical device rejected");
    check(!valid(mutateDevice(1,"identityVerified",true)), "unknown identity cannot be verified");
    {auto o=base; auto ec=o["ethercat"].toObject(); auto ds=ec["devices"].toArray();
     for(int i=0;i<3;++i) {auto d=ds[i].toObject(); auto m=d["match"].toObject(); m["alias"]=0; m["position"]=i; d["match"]=m; ds[i]=d;}
     ec["devices"]=ds; o["ethercat"]=ec; check(valid(o), "alias zero allowed at distinct positions");
     auto d=ds[1].toObject(); auto m=d["match"].toObject(); m["position"]=0; d["match"]=m; ds[1]=d;
     ec["devices"]=ds; o["ethercat"]=ec; check(!valid(o), "duplicate alias and position rejected");}
    auto mutateSignal = [&](const QString &section, const QString &key, const QJsonValue &value) {
        auto o=base; auto a=o[section].toArray(); auto item=a[0].toObject(); item[key]=value; a[0]=item; o[section]=a; return o;
    };
    check(!valid(mutateSignal("axes","deviceId","absent")), "missing device reference rejected");
    check(!valid(mutateSignal("axes","deviceId","force_ai")), "AI not a motor encoder");
    check(!valid(mutateSignal("axes","countsPerMm",0)), "zero position scale rejected");
    check(!valid(mutateSignal("axes","inwardSign",0)), "zero direction rejected");
    check(!valid(mutateSignal("axes","positionSource","serial_sensor")), "serial displacement not encoder");
    check(!valid(mutateSignal("forceInputs","deviceId","servo_present")), "force input must use AI");
    check(!valid(mutateSignal("forceInputs","scaleNPerCount",0)), "zero force scale rejected");
    check(!valid(mutateSignal("forceInputs","channelIndex",0.5)), "fractional channel rejected");
    check(!valid(mutateSignal("forceInputs","pdoVerified",true)), "unknown force PDO not verified");
    check(!valid(mutateSignal("forceInputs","rawType","guess")), "unknown data type rejected");
    check(!valid(mutateSignal("forceInputs","pdoEntry",QString("0x6000"))), "PDO must include typed metadata");
    QTemporaryDir temp; check(temp.isValid(), "temporary fixture directory");
    auto save = [&](const QString &name, const QJsonObject &o) {
        QString path=temp.filePath(name); QFile file(path); check(file.open(QIODevice::WriteOnly), "write fixture");
        file.write(QJsonDocument(o).toJson()); return path;
    };
    ConfigManager manager;
    const auto modern=save("modern.json",base);
    check(manager.loadFromFile(modern), "ConfigManager parses inventory");
    check(manager.isEthercatProfile(), "EtherCAT profile selected");
    check(manager.motorConfigs().isEmpty() && manager.displacementSensorConfigs().isEmpty() &&
          !manager.devicePresence().hasLoadCell && manager.serialPortConfig().portName.isEmpty(), "no phantom serial hardware");
    auto bad=base; bad["commissioning"]=QJsonObject{};
    check(!manager.loadFromFile(save("bad.json",bad)) && manager.isEthercatProfile(), "failed load keeps prior profile");
    const auto legacy=save("legacy.json",QJsonObject{{"motors",QJsonArray{QJsonObject{{"name","Motor_Left"},{"slaveId",1}}}}});
    check(manager.loadFromFile(legacy) && !manager.isEthercatProfile() && manager.motorConfigs().size()==1, "legacy profile compatible");
    check(manager.loadFromFile(legacy) && manager.motorConfigs().size()==1, "reload does not append devices");
    check(!manager.devicePresence().hasLoadCell, "missing loadcell is absent in legacy profile");
    check(manager.loadFromFile(modern) && manager.motorConfigs().isEmpty(), "switch back clears legacy devices");
    std::cout << "All " << count << " inventory/config checks passed\n";
}
