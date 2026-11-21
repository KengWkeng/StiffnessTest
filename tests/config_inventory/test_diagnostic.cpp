// Fake transport only. Never creates CliTransport with the real executable.
#include "tools/ethercat-diagnostics/diagnostics/RawDiagnostic.h"
#include <QBuffer>
#include <QCoreApplication>
#include <QEventLoop>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <iostream>
#include <cstdlib>
using namespace raw_diagnostic;
int count=0;
#define CHECK(x) do {++count;if (!(x)){std::cerr<<"FAIL "<<__LINE__<<": "<<#x<<"\n";std::exit(1);}} while(0)
class Fake final: public Transport {
    bool pending=false;quint64 generation=0;
public:
    QString mode;int rawReads=0, identityReads=0,delay=0;QVector<Command> commands;
    bool busy() const override{return pending;}
    void cancel() override{pending=false;++generation;}
    void request(const Command &c,int timeout,Done done) override {
        CHECK(!pending);CHECK(!arguments(c).isEmpty());commands<<c;pending=true;const auto token=generation;
        QTimer::singleShot(std::min(delay,timeout),this,[=] {
            if (token!=generation) return;pending=false;
            if (delay>timeout) {done({false,{},"test-only timeout"});return;}
            if (c.kind==Command::Slaves) {
                done({true,mode=="topology"?QByteArray("1  0:1  OP  +  EC3A-CPU\n"):
                    QByteArray("0  0:0  PREOP  +  LC10E_V1.04\n1  0:1  PREOP  +  EC3A-CPU\n"),{}});
            } else if (c.kind==Command::Identity) {
                ++identityReads;
                const quint32 values[]={0xb95,0,0x01010116,0};
                quint32 value=values[c.subIndex-1];
                if (mode=="identity" || (mode=="identity_after" && rawReads)) ++value;
                done({true,QString("0x%1 %2\n").arg(value,8,16,QChar('0')).arg(value).toLatin1(),{}});
            } else {
                ++rawReads;
                if (mode=="failure") done({false,{},"test-only failure,\"quoted\"\nnext"});
                else if (mode=="format") done({true,"NaN\n",{}});
                else done({true,c.rawType=="float32"?QByteArray("0\n"):QByteArray("0x0000 0\n"),{}});
            }
        });
    }
};
class BadSink:public QIODevice {
public:
    int writes=0;BadSink(){open(QIODevice::WriteOnly);}
    qint64 readData(char*,qint64)override{return -1;}
    qint64 writeData(const char*,qint64 n)override{return ++writes>1?-1:n;}
};
int main(int argc,char **argv) {
    QCoreApplication app(argc,argv);QFile file(argv[1]);CHECK(file.open(QIODevice::ReadOnly));
    auto root=QJsonDocument::fromJson(file.readAll()).object();HardwareInventory inv;QString error;
    CHECK(HardwareInventory::parse(root,inv,error));Policy policy;
    CHECK(!configure(inv,policy,error));
    QJsonObject d{{"transport","igh_cli_sdo_readonly"},{"executable","/usr/bin/ethercat"},{"strategy","sequential_sdo_diagnostic"},
        {"pollIntervalMs",10},{"processTimeoutMs",20},{"maxTransactionMs",1000},{"signalIds",QJsonArray{"force_left","force_right"}}};
    root["rawDiagnostic"]=d;CHECK(HardwareInventory::parse(root,inv,error));CHECK(configure(inv,policy,error));
    CHECK(policy.channels[0].channelIndex==0 && policy.channels[0].subIndex==1);
    CHECK(policy.channels[1].channelIndex==1 && policy.channels[1].subIndex==2);
    auto v1=inv;v1.document["schemaVersion"]=1;CHECK(!configure(v1,policy,error));
    auto invalid=inv;auto bad=d;bad["executable"]="/bin/sh";invalid.document["rawDiagnostic"]=bad;CHECK(!configure(invalid,policy,error));
    bad=d;bad["pollIntervalMs"]=QJsonValue::Null;invalid.document["rawDiagnostic"]=bad;CHECK(!configure(invalid,policy,error));
    double n=42;CHECK(parseNumber("0x0000 0\n","int16",n) && n==0);
    CHECK(parseNumber("0xffff -1\n","int16",n) && n==-1);
    CHECK(parseNumber("0x00110830 1116208\n","uint32",n) && n==1116208);
    CHECK(parseNumber("0\n","float32",n) && n==0);
    CHECK(parseNumber("-1.25e-3\n","float32",n)); // synthesized TEST-ONLY nonzero grammar
    for (const auto &s:{"NaN\n","Inf\n","1 trailing\n","1\n2\n","0x0001 0\n","0xffff 65535\n"}) {
        CHECK(!parseNumber(s,"int16",n));CHECK(std::isnan(n));
    }
    CHECK(!parseNumber("NaN\n","float32",n));CHECK(!parseNumber("1e300\n","float32",n));
    CHECK(csv("a,\"b\"\nc")=="\"a,\"\"b\"\"\nc\"");
    CHECK(arguments({Command::Raw,0,1,9,"float32"}).contains("float"));
    CHECK(arguments({Command::Raw,0,1,9,"float32"}).contains("0x6000"));
    CHECK(arguments({Command::Raw,0,1,1,"system"}).isEmpty());
    CHECK(arguments({Command::Identity,0,1,5,{}}).isEmpty());
    Fake fake;Session session(&fake);QBuffer buffer;buffer.open(QIODevice::ReadWrite);
    QVector<Sample> samples;bool guarded=false;QEventLoop loop;
    auto run=[&](int target) {
        QTimer watchdog;watchdog.setSingleShot(true);QObject::connect(&watchdog,&QTimer::timeout,&loop,[&]{std::cerr<<"watchdog\n";std::exit(1);});
        session.sampleReceived=[&](const Sample &s){samples<<s;if (samples.size()>=target) {session.stop();loop.quit();}};
        session.statusChanged=[&](const QString&){if (!session.running()) loop.quit();};
        watchdog.start(3000);loop.exec();CHECK(!session.running());
    };
    CHECK(session.startSink(inv,&buffer,error,[&](bool on){guarded=on;}));CHECK(guarded);
    CHECK(!session.startSink(inv,&buffer,error));run(2);CHECK(!guarded);CHECK(samples.size()==2);
    for (int i=0;i<2;++i) {
        CHECK(samples[i].readSuccess);CHECK(samples[i].raw && *samples[i].raw==0);
        CHECK(samples[i].channel.channelIndex==i);CHECK(samples[i].sequence==1);CHECK(samples[i].transactionAgeValid);
        CHECK(samples[i].receivedNs>=0);CHECK(samples[i].utc.endsWith('Z'));
    }
    CHECK(buffer.data().contains("\"unknown\",\"unknown\",\"false\",\"true\",\"unknown\",\"\",\"false\""));
    const auto firstSession=samples[0].session;
    samples.clear();buffer.close();buffer.setData({});buffer.open(QIODevice::ReadWrite);
    CHECK(session.startSink(inv,&buffer,error));run(2);CHECK(samples[0].session!=firstSession);CHECK(samples[0].sequence==1);
    for (const auto &mode:{"failure","format","identity","identity_after","topology","timeout","age"}) {
        fake.mode=mode;fake.rawReads=0;fake.delay=QString(mode)=="timeout"?30:QString(mode)=="age"?2:0;
        auto config=inv;if (QString(mode)=="age") {auto p=d;p["maxTransactionMs"]=1;config.document["rawDiagnostic"]=p;}
        samples.clear();buffer.close();buffer.setData({});buffer.open(QIODevice::ReadWrite);
        CHECK(session.startSink(config,&buffer,error));run(99);
        CHECK(samples.size()==1);CHECK(!samples[0].raw);CHECK(!samples[0].error.isEmpty());
        CHECK(!samples[0].transactionAgeValid);
        if (QString(mode)=="identity" || QString(mode)=="topology") CHECK(fake.rawReads==0);
        if (QString(mode)=="failure") CHECK(buffer.data().contains("\"\"quoted\"\"\nnext"));
    }
    fake.mode.clear();fake.delay=0;BadSink sink;samples.clear();
    CHECK(session.startSink(inv,&sink,error));run(99);CHECK(samples.isEmpty());
    QBuffer closed;CHECK(!session.startSink(inv,&closed,error));
    QTemporaryDir directory;CHECK(directory.isValid());
    CHECK(session.start(inv,directory.filePath("test-only.csv"),error));session.stop();
    CHECK(!session.start(inv,directory.filePath("test-only.csv"),error)); // never overwrite
    for (const auto &c:fake.commands) {
        const auto args=arguments(c);CHECK(args.contains("slaves") || args.contains("upload"));
        CHECK(!args.contains("download") && !args.contains("states") && !args.contains("activate"));
    }
    std::cout<<count<<" diagnostic assertions passed (FAKE only; no hardware)\n";
}
