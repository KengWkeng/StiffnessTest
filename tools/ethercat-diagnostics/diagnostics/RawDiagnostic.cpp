#include "RawDiagnostic.h"
#include "DiagnosticAccessPolicy.h"
#include <QDateTime>
#include <QUuid>
#include <limits>
#include <memory>

namespace raw_diagnostic {

bool positiveInt(const QJsonValue &v)
{
    return v.isDouble() && std::isfinite(v.toDouble()) && v.toDouble()>=1 &&
        v.toDouble()<=3600000 && v.toDouble()==std::floor(v.toDouble());
}

bool configure(const HardwareInventory &inventory, Policy &out, QString &error)
{
    auto fail=[&](const QString &s){error=s;return false;};
    const auto root=inventory.document;
    HardwareInventory checked;
    if (!HardwareInventory::parse(root,checked,error)) return false;
    if (root.value("schemaVersion").toInt()!=2) return fail("raw 诊断需显式 schema2；v1可读不代表采集就绪");
    const auto d=root.value("rawDiagnostic").toObject();
    const bool fake=d.value("transport")==QJsonValue("test_simulation");
    const auto sim=root.value("offlineSimulation").toObject();
    if(fake) {
        if(sim.value("enabled")!=QJsonValue(true) || sim.value("source")!=QJsonValue("TEST_SIMULATION") || sim.value("syntheticAssumptions")!=QJsonValue(true) ||
           d.value("strategy")!=QJsonValue("synthetic_sequential_raw") || !d.value("executable").isNull())return fail("fake需显式TEST_SIMULATION配置，禁止CLI回退");
        const auto inputs=d.value("fakeInputs").toArray();
        if(inputs.size()!=2)return fail("必须显式提供两路模拟数值假设");
        const auto ids=d.value("signalIds").toArray();
        for(int i=0;i<2;++i) {
            const auto f=inputs[i].toObject();
            if(ids.size()!=2 || f.value("signalId")!=ids[i] || !hardware_config::finiteNumber(f.value("base")) || !hardware_config::finiteNumber(f.value("amplitude")) ||
                std::abs(f.value("base").toDouble())+std::abs(f.value("amplitude").toDouble())>30000)return fail("模拟数值缺失或超出保守raw范围");
        }
    }
    if ((!fake && (d.value("transport")!=QJsonValue("igh_cli_sdo_readonly") ||
        d.value("executable")!=QJsonValue("/usr/bin/ethercat") ||
        d.value("strategy")!=QJsonValue("sequential_sdo_diagnostic"))) ||
        !positiveInt(d.value("pollIntervalMs")) || !positiveInt(d.value("processTimeoutMs")) ||
        !positiveInt(d.value("maxTransactionMs")))
        return fail("需显式配置白名单CLI、顺序SDO诊断策略、软件轮询/超时/事务年龄判据（非硬件周期）");
    const auto ec=root.value("ethercat").toObject();
    if (ec.value("masterIndexVerified")!=QJsonValue(true)) return fail("主站编号尚未核验");
    Policy p; p.master=ec.value("masterIndex").toInt();p.executable=d.value("executable").toString();
    p.pollMs=d.value("pollIntervalMs").toInt();p.timeoutMs=d.value("processTimeoutMs").toInt();
    p.maxTransactionMs=d.value("maxTransactionMs").toInt();
    const auto selected=d.value("signalIds").toArray();
    if (selected.size()!=2 || !selected[0].isString() || !selected[1].isString() || selected[0]==selected[1])
        return fail("必须显式选择两个不同的 raw 诊断候选信号；不等于已核验力绑定");
    for (const auto &id:selected) {
        QJsonObject signal, device;
        for (const auto &s:root.value("forceInputs").toArray())
            if (s.toObject().value("id")==id) signal=s.toObject();
        if (signal.isEmpty()) return fail("诊断信号不存在");
        for (const auto &v:ec.value("devices").toArray())
            if (v.toObject().value("id")==signal.value("deviceId")) device=v.toObject();
        if (device.value("kind")!=QJsonValue("analog_input") || device.value("identityVerified")!=QJsonValue(true) ||
            device.value("enabled")!=QJsonValue(true)) return fail("诊断只允许显式启用且身份已核验的模拟量设备");
        const auto m=device.value("match").toObject();
        for (const auto &k:{"alias","position","vendorId","productCode","revision","serialNumber"})
            if (!m.contains(k) || m.value(k).isNull()) return fail("身份匹配信息不完整");
        const auto entry=signal.value("pdoEntry").toObject();
        const auto type=signal.value("rawType").toString();
        const auto channel=signal.value("channelIndex");
        // Only empirically described AI objects are readable. No configurable arbitrary CoE writes/objects.
        if (channel.isNull() || channel.toInt(-1)<0 || channel.toInt()>7 || entry.value("index")!=QJsonValue("0x6000") ||
            !((type=="int16" && entry.value("subIndex").toInt(-1)==channel.toInt()+1 && entry.value("bitLength").toInt()==16) ||
              (type=="float32" && entry.value("subIndex").toInt(-1)==channel.toInt()+9 && entry.value("bitLength").toInt()==32)))
            return fail("只支持已描述的6000 int16/float32通道；零基通道与子索引不符或未知");
        Channel c; c.signalId=id.toString();c.deviceId=device.value("id").toString();c.rawType=type;
        c.channelIndex=channel.toInt();c.position=m.value("position").toInt();c.alias=m.value("alias").toInt();
        c.subIndex=entry.value("subIndex").toInt();c.match=m; p.channels.push_back(c);
    }
    out=p;error.clear();return true;
}

QStringList arguments(const Command &c)
{
    if (c.master<0 || c.master>65535 || c.position<0 || c.position>65535) return {};
    const QStringList base{"--master",QString::number(c.master)};
    if (c.kind==Command::Slaves) return base+QStringList{"slaves"};
    if (c.kind==Command::Identity && c.subIndex>=1 && c.subIndex<=4)
        return base+QStringList{"upload","--position",QString::number(c.position),"--type","uint32","0x1018",QString::number(c.subIndex)};
    if (c.kind==Command::Raw &&
        ((c.rawType=="int16" && c.subIndex>=1 && c.subIndex<=8) ||
         (c.rawType=="float32" && c.subIndex>=9 && c.subIndex<=16)))
        return base+QStringList{"upload","--position",QString::number(c.position),"--type",c.rawType=="float32"?"float":"int16","0x6000",QString::number(c.subIndex)};
    return {};
}

void DisabledTransport::request(const Command &, int, Done done)
{
    const auto token = m_generation;
    QTimer::singleShot(0, this, [this, token, done = std::move(done)] {
        if (token == m_generation)
            done(Reply{false, {}, QStringLiteral("离线软件：默认DisabledTransport，不构造真实传输")});
    });
}

CliTransport::CliTransport(const QString &executable, QObject *parent) : Transport(parent), program(executable)
{}

CliTransport::~CliTransport()
{ cancel(); }

bool CliTransport::busy() const
{return !process.isNull();}

void CliTransport::cancel()
{
        if (!process) return;
        auto *p=process.data();
        p->setProperty("cancelled",true);
        p->kill(); // 保持忙状态，直到异步结束回调回收子进程。

    }

void CliTransport::request(const Command &c, int timeoutMs, Done done)
{
    if (!DiagnosticAccessPolicy::realCliEnabled) {
        QTimer::singleShot(0, this, [done = std::move(done)] {
            done(Reply{false, {}, QStringLiteral("离线软件：真实CLI入口关闭，不连接硬件")});
        });
        return;
    }

        const auto args=arguments(c);
        if (busy() || program!="/usr/bin/ethercat" || args.isEmpty() || timeoutMs<1) {
            QTimer::singleShot(0,this,[done]{done({false,{},"CLI白名单/进程守卫拒绝"});});return;
        }
        auto *p=new QProcess(this); process=p;
        auto *timer=new QTimer(p);timer->setSingleShot(true);
        auto completed=std::make_shared<bool>(false);
        auto finish=[this,p,timer,done,completed](Reply reply) {
            if (*completed) return; *completed=true; timer->stop();
            if (process==p) process.clear();
            p->disconnect(this); p->deleteLater(); if (!p->property("cancelled").toBool()) done(reply);
        };
        connect(timer,&QTimer::timeout,this,[p,completed] {if (!*completed) {p->setProperty("timedOut",true);p->kill();}});
        connect(p,&QProcess::errorOccurred,this,[finish](QProcess::ProcessError e) {
            if (e==QProcess::FailedToStart) finish({false,{},"CLI进程启动失败"});
        });
        auto out=std::make_shared<QByteArray>(), err=std::make_shared<QByteArray>();
        auto collect=[p,out,err] {
            *out+=p->readAllStandardOutput(); *err+=p->readAllStandardError();
            if (out->size()+err->size()>65536) {p->setProperty("outputOverflow",true);p->kill();}
        };
        connect(p,qOverload<int,QProcess::ExitStatus>(&QProcess::finished),this,[p,finish,out,err,collect](int code,QProcess::ExitStatus status) {
            collect();
            if (p->property("timedOut").toBool()) finish({false,{},"CLI超时"});
            else if (p->property("outputOverflow").toBool()) finish({false,{},"CLI输出超过上限"});
            else if (code!=0 || status!=QProcess::NormalExit || !err->isEmpty()) finish({false,{},"CLI失败: "+QString::fromUtf8(*err)});
            else finish({true,*out,{}});
        });
        connect(p,&QProcess::readyReadStandardOutput,this,collect);
        connect(p,&QProcess::readyReadStandardError,this,collect);
        p->setProgram(program);p->setArguments(args);p->setProcessChannelMode(QProcess::SeparateChannels);
        p->start(QIODevice::ReadOnly);timer->start(timeoutMs);
    }

bool parseNumber(const QByteArray &bytes, const QString &type, double &out)
{
    out=std::numeric_limits<double>::quiet_NaN();
    const QString text=QString::fromLatin1(bytes);
    if (type=="float32") {
        const QRegularExpression pattern("\\A[-+]?(?:[0-9]+(?:\\.[0-9]*)?|\\.[0-9]+)(?:[eE][-+]?[0-9]+)?\\n?\\z");
        if (!pattern.match(text).hasMatch()) return false;
        bool ok=false;double n=text.trimmed().toDouble(&ok);
        if (!ok || !std::isfinite(n) || std::abs(n)>std::numeric_limits<float>::max()) return false;
        out=n;return true;
    }
    const int digits=type=="int16"?4:type=="uint32"?8:0;
    if (!digits) return false;
    const QRegularExpression pattern(QString("\\A0x([0-9a-fA-F]{%1}) (-?[0-9]+)\\n?\\z").arg(digits));
    const auto m=pattern.match(text);if (!m.hasMatch()) return false;
    bool ok=false;const auto bits=m.captured(1).toULongLong(&ok,16);if (!ok) return false;
    const auto n=m.captured(2).toLongLong(&ok,10);if (!ok) return false;
    if (type=="int16") {if (n<-32768 || n>32767 || (static_cast<quint64>(n)&0xffff)!=bits) return false;}
    else if (n<0 || n>0xffffffffLL || static_cast<quint64>(n)!=bits) return false;
    out=static_cast<double>(n);return true;
}

bool topologyMatches(const QByteArray &bytes, const Channel &c)
{
    const auto lines=QString::fromUtf8(bytes).split('\n',Qt::SkipEmptyParts);
    if (lines.isEmpty()) return false;
    QSet<int> positions; bool found=false;
    // IgH非零别名后的位置是相对位置，不是绝对总线位置。
    // 当前拒绝未经实现的非零别名，不能猜测相对拓扑。
    if (c.alias!=0) return false;
    const QRegularExpression re("\\A([0-9]+) +([0-9]+):([0-9]+) +PREOP +\\+ +[^\\r\\n]+\\z");
    for (const auto &line:lines) {
        const auto m=re.match(line);if (!m.hasMatch()) return false;
        const int pos=m.captured(1).toInt();if (positions.contains(pos)) return false;positions.insert(pos);
        if (pos==c.position) {
            if (m.captured(2).toInt()!=c.alias || m.captured(3).toInt()!=pos) return false;
            found=true;
        }
    }
    return found; // 非PREOP或未知格式均停止；设备名不作为身份依据。
}

QString csv(QString s)
{s.replace('"',"\"\"");return '"'+s+'"';}

bool Session::write(const QByteArray &bytes)
{
        if (!sink || sink->write(bytes)!=bytes.size()) return false;
        auto *f=qobject_cast<QFile *>(sink);
        return !f || f->flush();
    }

void Session::report(const QString &s)
{if (statusChanged) statusChanged(s);}

void Session::complete(const QString &error)
{
        current.receivedNs=clock.nsecsElapsed();current.utc=QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs);
        current.elapsedNs=current.receivedNs-started;current.error=error;
        if (error.isEmpty() && pendingRaw) {current.receivedNs=rawReceivedNs;current.utc=rawReceivedUtc;}
        current.readSuccess=error.isEmpty();
        current.transactionAgeValid=current.readSuccess && current.elapsedNs<=qint64(policy.maxTransactionMs)*1000000;
        if (!current.transactionAgeValid && error.isEmpty()) current.error="事务年龄超限；源样本年龄仍未知";
        current.raw=current.readSuccess && current.transactionAgeValid ? pendingRaw : std::nullopt;
        const auto &c=current.channel;
        QStringList row{sessionId,"host_utc+session_monotonic;source_unknown",current.utc,QString::number(current.receivedNs),
            QString::number(current.sequence),c.signalId,c.deviceId,QString::number(policy.master),QString::number(c.position),QString::number(c.alias),
            QString::number(c.channelIndex),"0x6000",QString::number(c.subIndex),c.rawType,
            current.raw?QString::number(*current.raw,'g',17):QString(),current.readSuccess?"true":"false",current.error,
            QString::number(current.elapsedNs),QString::number(policy.maxTransactionMs),current.transactionAgeValid?"true":"false",
            "unknown","unknown","false","true","unknown","","false",transport->sourceLabel()};
        QStringList quoted;for (const auto &v:row) quoted<<csv(v);
        if (!write((quoted.join(',')+"\r\n").toUtf8())) {stop("CSV写盘失败；诊断停止");return;}
        if (sampleReceived) sampleReceived(current);
        if (!active) return; // 观察者可能在回调内停止会话。
        if (!current.readSuccess || !current.transactionAgeValid) {stop(current.error);return;}
        channelIndex=(channelIndex+1)%policy.channels.size();
        next.start(channelIndex==0?policy.pollMs:0);
    }

void Session::beginChannel()
{
        if (!active) return;
        current=Sample{};current.session=sessionId;current.channel=policy.channels[channelIndex];
        current.transportSource=transport->sourceLabel();current.sequence=++sequences[channelIndex];pendingRaw.reset();step=0;started=clock.nsecsElapsed();advance();
    }

void Session::advance()
{
        if (!active) return;
        // 每通道事务：拓扑和四项身份→原始量→再次核验拓扑和四项身份。
        // 前后检查能发现身份变化，但不能让多次SDO成为原子周期采样。
        if (step==11) {complete();return;}
        Command c;c.master=policy.master;c.position=current.channel.position;
        if (step==0 || step==6) c.kind=Command::Slaves;
        else if (step==5) {c.kind=Command::Raw;c.subIndex=current.channel.subIndex;c.rawType=current.channel.rawType;}
        else {c.kind=Command::Identity;c.subIndex=step<5?step:step-6;}
        const auto token=generation;
        transport->request(c,policy.timeoutMs,[this,token,c](Reply reply) {
            if (!active || token!=generation) return;
            if (!reply.ok) {complete(reply.error.isEmpty()?"读取失败":reply.error);return;}
            if (c.kind==Command::Slaves) {
                if (!topologyMatches(reply.output,current.channel)) {complete("拓扑/alias/PREOP核验失败或输出格式未知");return;}
            } else {
                double value;
                if (!parseNumber(reply.output,c.kind==Command::Identity?"uint32":c.rawType,value)) {complete("数值格式未知或超范围");return;}
                if (c.kind==Command::Identity) {
                    const QStringList keys{"vendorId","productCode","revision","serialNumber"};
                    const auto text=current.channel.match.value(keys[c.subIndex-1]).toString();bool ok=false;
                    const auto expected=text.toULongLong(&ok,text.startsWith("0x")?16:10);
                    if (!ok || value!=static_cast<double>(expected)) {complete("设备身份变化/不匹配");return;}
                } else {
                    pendingRaw=value;rawReceivedNs=clock.nsecsElapsed();
                    rawReceivedUtc=QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs);
                }
            }
            ++step;advance();
        });
    }

Session::Session(Transport *t, QObject *parent) : QObject(parent), transport(t)
{
        next.setSingleShot(true);connect(&next,&QTimer::timeout,this,[this]{beginChannel();});
    }

Session::~Session()
{statusChanged={};sampleReceived={};stop();}

bool Session::running() const
{return active;}

bool Session::start(const HardwareInventory &inventory, const QString &path, QString &error, std::function<void(bool)> configurationGuard)
{
        if (active || transport->busy()) {error="诊断已运行或进程尚未退出";return false;}
        if (!configure(inventory,policy,error)) return false;
        file.setFileName(path);
        if (!file.open(QIODevice::WriteOnly|QIODevice::NewOnly)) {error="无法新建CSV（不覆盖已有日志）: "+file.errorString();return false;}
        if (!startSink(inventory,&file,error,std::move(configurationGuard))) {file.close();return false;}
        return true;
    }

bool Session::startSink(const HardwareInventory &inventory, QIODevice *output, QString &error, std::function<void(bool)> configurationGuard)
{
        if (active || transport->busy()) {error="诊断已运行或进程尚未退出";return false;}
        if (!configure(inventory,policy,error)) return false;
        if (!output || !output->isOpen() || !output->isWritable()) {
            error="CSV输出尚未打开或不可写";
            return false;
        }
        sink=output;
        const QByteArray header="session,timeSource,receivedUtc,receivedMonotonicNs,channelSequence,signalId,deviceId,master,position,alias,channelIndex,objectIndex,subIndex,rawType,raw,readSuccess,error,transactionElapsedNs,maxTransactionMs,transactionAgeValid,sourceTime,sourceAge,sourceAgeValid,uncalibrated,rawUnit,newtons,cyclicFeedbackValid,transportSource\r\n";
        if (!write(header)) {sink=nullptr;error="CSV表头写入失败";return false;}
        guard=std::move(configurationGuard);active=true;++generation;clock.start();
        sessionId=QUuid::createUuid().toString(QUuid::WithoutBraces);sequences=QVector<quint64>(2,0);channelIndex=0;
        if (guard) guard(true);
        report("SDO原始量诊断已开始；非实时PDO、源年龄未知、不是有效N，运动许可不变");next.start(0);error.clear();return true;
    }

void Session::stop(const QString &reason)
{
        if (!active) return;
        active=false;++generation;next.stop();transport->cancel();pendingRaw.reset();
        if (file.isOpen()) {if (!file.flush()) report("CSV关闭前flush失败");file.close();}
        sink=nullptr;if (guard) guard(false);guard={};report(reason);
    }

} // namespace raw_diagnostic


namespace raw_diagnostic {
FakeTransport::FakeTransport(const QJsonObject &snapshot):m_snapshot(snapshot) {}
void FakeTransport::request(const Command &command,int,Done done) {
    if(m_pending){done({false,{},"TEST_SIMULATION transport busy"});return;}
    m_pending=true;const auto token=m_generation;
    QTimer::singleShot(1,this,[this,token,command,done]{
        if(token!=m_generation)return;
        m_pending=false;
        HardwareInventory inventory;QString error;Policy policy;
        if(!HardwareInventory::parse(m_snapshot,inventory,error) || !configure(inventory,policy,error)) {done({false,{},error});return;}
        if(command.kind==Command::Slaves) {
            QByteArray output;QSet<int> positions;
            for(const auto &channel:policy.channels)if(!positions.contains(channel.position)) {
                positions.insert(channel.position);
                output+=QString("%1  0:%1  PREOP  +  TEST_SIMULATION\n").arg(channel.position).toLatin1();
            }
            done({true,output,{}});return;
        }
        for(int i=0;i<policy.channels.size();++i) {
            const auto &channel=policy.channels[i];if(channel.position!=command.position)continue;
            if(command.kind==Command::Identity) {
                const char *keys[]={"vendorId","productCode","revision","serialNumber"};
                if(command.subIndex<1 || command.subIndex>4)break;
                const auto field=channel.match.value(keys[command.subIndex-1]);
                const quint32 value=field.isString() ? field.toString().toULongLong(nullptr,0) : static_cast<quint32>(field.toDouble());
                done({true,QString("0x%1 %2\n").arg(value,8,16,QChar('0')).arg(value).toLatin1(),{}});return;
            }
            if(channel.subIndex!=command.subIndex || channel.rawType!=command.rawType)continue;
            const auto f=m_snapshot.value("rawDiagnostic").toObject().value("fakeInputs").toArray()[i].toObject();
            const double value=f.value("base").toDouble()+f.value("amplitude").toDouble()*std::sin(++m_sequence*0.2);
            if(command.rawType=="float32")done({true,QString::number(value,'g',8).toLatin1()+"\n",{}});
            else {const int n=qRound(value);done({true,QString("0x%1 %2\n").arg(n&0xffff,4,16,QChar('0')).arg(n).toLatin1(),{}});}
            return;
        }
        done({false,{},"TEST_SIMULATION unknown synthetic channel"});
    });
}
}
