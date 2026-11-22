#include <QtTest>
#include <QSignalSpy>
#include <QTemporaryFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <QDateTime>
#include <cmath>
#include "devices/ModbusDisplacementSensor.h"
#include "hal/ModbusRtuAdapter.h"
#include "experiment/HardwareAccessPolicy.h"

// 全部为TEST_SIMULATION：实例化原适配器，但不调用连接/轮询启动，不创建串口。
class DisplacementTest : public QObject {
    Q_OBJECT
    QJsonObject fixture() {
        QFile f(QString(TEST_SOURCE_ROOT)+"/configs/modbus-displacement-unconfigured.json");
        if(!f.open(QIODevice::ReadOnly))qFatal("missing fixture");
        return QJsonDocument::fromJson(f.readAll()).object();
    }
    bool load(ConfigManager &manager,const QJsonObject &object) {
        QTemporaryFile f;if(!f.open())return false;
        f.write(QJsonDocument(object).toJson());f.flush();return manager.loadFromFile(f.fileName());
    }
    QJsonObject enabled() {
        auto root=fixture();auto array=root["displacementSensors"].toArray();array.removeLast();
        auto c=array[0].toObject();c["enabled"]=true;c["slaveId"]=1;c["maxSampleAgeMs"]=1000;array[0]=c;
        root["displacementSensors"]=array;auto serial=root["serialPort"].toObject();
        serial["portName"]="TEST_ONLY_NEVER_OPENED";root["serialPort"]=serial;return root;
    }
    DisplacementSensorConfig config(int age=1000,bool reverse=false) {
        DisplacementSensorConfig c;c.name="DisplacementSensor_1";c.slaveId=1;c.enabled=true;
        c.schemaVersion=1;c.rawUnit="0.1um";c.unit="mm";c.wordOrder="ABCD";
        c.maxSampleAgeMs=age;c.reverseReading=reverse;return c;
    }
    // 仅核对手册固定向量的CRC；生产收发/CRC/功能码/异常帧依然由Qt SerialBus处理。
    static quint16 crc(const QByteArray &bytes) {
        quint16 c=0xffff;
        for(const auto b:bytes){c^=quint8(b);for(int i=0;i<8;++i)c=(c&1)?(c>>1)^0xa001:c>>1;}
        return c;
    }
    static QByteArray appendCrc(QByteArray data) {
        auto c=crc(data);data.append(char(c&255));data.append(char(c>>8));return data;
    }
private slots:
    void protocolAndManualVectors() {
        QVERIFY(!HardwareAccessPolicy::enabled);
        const auto cmd=ModbusDisplacementSensor::readCommand(1);
        QCOMPARE(cmd.slaveId,quint8(1));QCOMPARE(cmd.startAddress,quint16(0x37));
        QCOMPARE(cmd.readCount,quint16(2));QVERIFY(!cmd.isWrite);QVERIFY(cmd.writeValues.isEmpty());
        QCOMPARE(cmd.priority,CommandPriority::Poll);
        // 原适配器把readCount编码为HoldingRegisters/03；不新增生产RTU编码器。
        QByteArray request;request.append(char(cmd.slaveId));request.append(char(3));
        request.append(char(cmd.startAddress>>8));request.append(char(cmd.startAddress&255));
        request.append(char(cmd.readCount>>8));request.append(char(cmd.readCount&255));
        QCOMPARE(appendCrc(request),QByteArray::fromHex("01030037000275c5"));
        ModbusRtuAdapter adapter;ModbusDisplacementSensor sensor(config(),&adapter);
        QSignalSpy reads(&sensor,&IDisplacementSensor::displacementRead);
        qint64 ts=QDateTime::currentMSecsSinceEpoch()-5;
        const QList<QByteArray> frames{QByteArray::fromHex("0103040001e240e2a3"),QByteArray::fromHex("010304ffffff24bbfc")};
        const QList<double> expected{12.3456,-0.0220};
        for(int i=0;i<frames.size();++i){
            const auto &f=frames[i];QCOMPARE(appendCrc(f.first(7)),f);
            QByteArray corrupt=f;corrupt[4]=char(quint8(corrupt[4])^1);
            QVERIFY(appendCrc(corrupt.first(7))!=corrupt);
            QVector<quint16> words{quint16((quint8(f[3])<<8)|quint8(f[4])),quint16((quint8(f[5])<<8)|quint8(f[6]))};
            emit adapter.replyReceived(1,0x37,words,ts++);
            QCOMPARE(reads.size(),i+1);QVERIFY(std::abs(sensor.snapshot().value_mm-expected[i])<1e-10);
        }
        QVERIFY(!adapter.isConnected());
    }
    void signedBoundaries_data() {
        QTest::addColumn<QVector<quint16>>("words");QTest::addColumn<bool>("reverse");
        QTest::addColumn<qint32>("raw");QTest::addColumn<double>("mm");
        QTest::newRow("zero")<<QVector<quint16>{0,0}<<false<<qint32(0)<<0.;
        QTest::newRow("one-count")<<QVector<quint16>{0,1}<<false<<qint32(1)<<0.0001;
        QTest::newRow("minus-one")<<QVector<quint16>{0xffff,0xffff}<<false<<qint32(-1)<<-0.0001;
        QTest::newRow("min")<<QVector<quint16>{0x8000,0}<<false<<std::numeric_limits<qint32>::min()<<-214748.3648;
        QTest::newRow("min-reversed")<<QVector<quint16>{0x8000,0}<<true<<std::numeric_limits<qint32>::min()<<214748.3648;
        QTest::newRow("max")<<QVector<quint16>{0x7fff,0xffff}<<false<<std::numeric_limits<qint32>::max()<<214748.3647;
        QTest::newRow("ABCD")<<QVector<quint16>{0x0001,0xe240}<<false<<qint32(123456)<<12.3456;
        QTest::newRow("positive-reversed")<<QVector<quint16>{0x0001,0xe240}<<true<<qint32(123456)<<-12.3456;
    }
    void signedBoundaries() {
        QFETCH(QVector<quint16>,words);QFETCH(bool,reverse);QFETCH(qint32,raw);QFETCH(double,mm);
        qint32 got;double value;
        QVERIFY(ModbusDisplacementSensor::decodeRegisters(words,reverse,got,value));
        QCOMPARE(got,raw);QVERIFY(std::abs(value-mm)<1e-9);
        for(const QVector<quint16> &bad:{QVector<quint16>{},QVector<quint16>{1},QVector<quint16>{1,2,3}})
            QVERIFY(!ModbusDisplacementSensor::decodeRegisters(bad,false,got,value));
    }
    void configuration() {
        ConfigManager manager;QVERIFY2(load(manager,fixture()),qPrintable(manager.lastError()));
        QCOMPARE(manager.devicePresence().dispCount,0);QCOMPARE(manager.serialPortConfig().portName,QString());
        for (const auto *example : {"config.json", "AllDevice.json"}) {
            ConfigManager exampleManager;
            QVERIFY2(exampleManager.loadFromFile(QString(TEST_SOURCE_ROOT)+"/"+example),qPrintable(exampleManager.lastError()));
            QCOMPARE(exampleManager.devicePresence().dispCount,0);
            QVERIFY(exampleManager.serialPortConfig().portName.isEmpty());
        }
        const auto c=manager.displacementSensorConfigs()[0];QCOMPARE(c.slaveId,0);QVERIFY(!c.enabled);
        QString error;QVERIFY(!c.ready(error));
        QVERIFY2(load(manager,enabled()),qPrintable(manager.lastError()));
        QCOMPARE(manager.devicePresence().dispCount,1);QCOMPARE(manager.modbusConfig().interFrameDelayMs,30);
        QCOMPARE(manager.serialPortConfig().baudRate,38400);QCOMPARE(manager.displacementSensorConfigs()[0].schemaVersion,1);
        const QList<QPair<QString,QJsonValue>> badFields{{"slaveId",0},{"slaveId",248},{"slaveId",254},{"slaveId",1.5},
            {"slaveId",QJsonValue::Null},{"schemaVersion",0},{"schemaVersion",2},{"rawUnit","mm"},{"unit","um"},
            {"wordOrder","CDAB"},{"enabled","true"},{"reverseReading",1},{"maxSampleAgeMs",0},
            {"maxSampleAgeMs",QJsonValue::Null},{"maxSampleAgeMs",-1},{"startAddress",0},{"scale",0.001},{"name"," "}};
        for(const auto &field:badFields){
            auto root=enabled();auto arr=root["displacementSensors"].toArray();auto object=arr[0].toObject();
            object[field.first]=field.second;arr[0]=object;root["displacementSensors"]=arr;
            QVERIFY2(!load(manager,root),qPrintable(field.first));
            QCOMPARE(manager.displacementSensorConfigs()[0].slaveId,1); // 失败不能部分覆盖旧配置。
        }
        for(const auto &key:{"schemaVersion","slaveId","enabled","maxSampleAgeMs","rawUnit"}){
            auto root=enabled();auto arr=root["displacementSensors"].toArray();auto object=arr[0].toObject();
            object.remove(key);arr[0]=object;root["displacementSensors"]=arr;QVERIFY(!load(manager,root));
        }
        for(const auto &key:{"portName","baudRate","dataBits","stopBits","parity"}){
            auto root=enabled();auto serial=root["serialPort"].toObject();serial.remove(key);root["serialPort"]=serial;
            QVERIFY(!load(manager,root));
        }
        for(const auto &key:{"timeoutMs","numberOfRetries","pollingIntervalMs","interFrameDelayMs"}){
            auto root=enabled();auto bus=root["modbus"].toObject();bus[key]=-1;root["modbus"]=bus;
            QVERIFY(!load(manager,root));
        }
        auto root=enabled();auto bus=root["modbus"].toObject();bus["interFrameDelayMs"]=29;root["modbus"]=bus;
        QVERIFY(!load(manager,root));
        root=enabled();auto serial=root["serialPort"].toObject();serial["baudRate"]=115200;root["serialPort"]=serial;
        QVERIFY(!load(manager,root));
        root=enabled();auto arr=root["displacementSensors"].toArray();arr.append(arr[0]);root["displacementSensors"]=arr;
        QVERIFY(!load(manager,root));
        root=enabled();root["motors"]=QJsonArray{QJsonObject{{"name","legacy"},{"slaveId",1}}};
        QVERIFY(!load(manager,root));
        root=enabled();root["loadCell"]=QJsonObject{{"slaveId",1}};
        QVERIFY(!load(manager,root));
    }
    void preserveExistingProfileGuard() {
        ConfigManager manager;
        QVERIFY(manager.loadFromFile(QString(TEST_SOURCE_ROOT)+"/configs/ethercat-bench-readonly.json"));
        QVERIFY(manager.isEthercatProfile());QVERIFY(manager.displacementSensorConfigs().isEmpty());
        QFile file(QString(TEST_SOURCE_ROOT)+"/configs/ethercat-bench-readonly.json");QVERIFY(file.open(QIODevice::ReadOnly));
        auto root=QJsonDocument::fromJson(file.readAll()).object();
        auto extension=fixture();for(auto i=extension.begin();i!=extension.end();++i)root[i.key()]=i.value();
        auto serial=root["serialPort"].toObject();serial["enabled"]=false;root["serialPort"]=serial;
        QVERIFY(!load(manager,root)); // 不偷偷绕过既有只读清单禁止混装的安全边界。
        QVERIFY(manager.displacementSensorConfigs().isEmpty());
    }
    void invalidationAndNoWrites() {
        ModbusRtuAdapter adapter;ModbusDisplacementSensor sensor(config(),&adapter);
        QSignalSpy reads(&sensor,&IDisplacementSensor::displacementRead);
        QSignalSpy zeros(&sensor,&IDisplacementSensor::zeroComplete);
        QSignalSpy errors(&sensor,&ModbusDisplacementSensor::acquisitionError);
        QSignalSpy changes(&sensor,&ModbusDisplacementSensor::sampleChanged);
        QVERIFY(!sensor.snapshot().valid);QVERIFY(std::isnan(sensor.snapshot().value_mm));
        sensor.zero();QCOMPARE(zeros.size(),0);QCOMPARE(errors.size(),1);
        sensor.requestDisplacement();QVERIFY(!adapter.isConnected()); // 仅原队列，适配器未连接直接丢弃。
        const auto ts=QDateTime::currentMSecsSinceEpoch()-10;
        emit adapter.replyReceived(2,0x37,{0,1},ts);emit adapter.replyReceived(1,0,{0,1},ts);
        QCOMPARE(reads.size(),0);QCOMPARE(changes.size(),0);
        emit adapter.replyReceived(1,0x37,{0,1},ts);QCOMPARE(reads.size(),1);
        QVERIFY(sensor.snapshot().valid);QCOMPARE(sensor.snapshot().sequence,quint64(1));
        emit adapter.replyError(2,0x37,"other");QVERIFY(sensor.snapshot().valid);
        emit adapter.replyError(1,0x37,"TEST protocol error");QVERIFY(!sensor.snapshot().valid);
        QVERIFY(std::isnan(sensor.snapshot().value_mm));QCOMPARE(reads.size(),1);
        emit adapter.replyReceived(1,0x37,{0,2},ts);QCOMPARE(reads.size(),1); // 重复不当新样本。
        emit adapter.replyReceived(1,0x37,{0,2},ts+1);QCOMPARE(reads.size(),2);
        emit adapter.deviceTimeout(1);QVERIFY(!sensor.snapshot().valid);QCOMPARE(reads.size(),2);
        emit adapter.replyReceived(1,0x37,{0,3},ts+2);QCOMPARE(reads.size(),3);
        emit adapter.replyReceived(1,0x37,{0,3,4},ts+3);QVERIFY(!sensor.snapshot().valid);
        QCOMPARE(reads.size(),3);QCOMPARE(sensor.snapshot().sequence,quint64(3));
        emit adapter.replyReceived(1,0x37,{0,4},ts+4);QVERIFY(sensor.snapshot().valid);
        emit adapter.busFault();QVERIFY(!sensor.snapshot().valid);
        emit adapter.replyReceived(1,0x37,{0,5},ts+5);QVERIFY(sensor.snapshot().valid);
        emit adapter.disconnected();QVERIFY(!sensor.snapshot().valid);
        emit adapter.replyReceived(1,0x37,{0,6},ts+6);QVERIFY(!sensor.snapshot().valid);
        QCOMPARE(sensor.snapshot().sequence,quint64(5));QCOMPARE(zeros.size(),0);
    }
    void staleAndClockRejection() {
        ModbusRtuAdapter adapter;ModbusDisplacementSensor sensor(config(30),&adapter);
        QSignalSpy reads(&sensor,&IDisplacementSensor::displacementRead);
        QSignalSpy changes(&sensor,&ModbusDisplacementSensor::sampleChanged);
        const auto now=QDateTime::currentMSecsSinceEpoch();
        emit adapter.replyReceived(1,0x37,{0,1},now-100);QCOMPARE(reads.size(),0);
        emit adapter.replyReceived(1,0x37,{0,1},now+100000);QCOMPARE(reads.size(),0);
        emit adapter.replyReceived(1,0x37,{0,1},now);QVERIFY(sensor.snapshot().valid);
        QTest::qSleep(45); // 不处理事件，验证snapshot自身仍能拒绝过期。
        QVERIFY(!sensor.snapshot().valid);QVERIFY(std::isnan(sensor.snapshot().value_mm));
        QTRY_VERIFY_WITH_TIMEOUT(changes.size()>=4,500);
        QCOMPARE(reads.size(),1);QCOMPARE(sensor.snapshot().sequence,quint64(1));
        emit adapter.replyReceived(1,0x37,{0,2},now-1);QCOMPARE(reads.size(),1);
        emit adapter.replyReceived(1,0x37,{0,2},QDateTime::currentMSecsSinceEpoch());
        QCOMPARE(reads.size(),2);QVERIFY(sensor.snapshot().valid);
    }
    void queuedNonRtAdapter() {
        QThread worker;ModbusRtuAdapter adapter;auto *owner=QThread::currentThread();
        adapter.moveToThread(&worker);worker.start();
        ModbusDisplacementSensor sensor(config(),&adapter);
        QSignalSpy reads(&sensor,&IDisplacementSensor::displacementRead);
        sensor.requestDisplacement();
        QMetaObject::invokeMethod(&adapter,[&adapter]{
            emit adapter.replyReceived(1,0x37,{0x0001,0xe240},QDateTime::currentMSecsSinceEpoch());
        },Qt::QueuedConnection);
        // 先还原归属并结束线程，再断言，以免失败时留下运行中的线程。
        const bool received=reads.wait(1000);
        QMetaObject::invokeMethod(&adapter,[&adapter,owner]{adapter.moveToThread(owner);},Qt::BlockingQueuedConnection);
        worker.quit();worker.wait();
        QVERIFY(received);QVERIFY(sensor.snapshot().valid);
        QVERIFY(std::abs(sensor.snapshot().value_mm-12.3456)<1e-10);
        QVERIFY(!adapter.isConnected());
    }
    void disabledAndAdapterLifetime() {
        auto *adapter=new ModbusRtuAdapter;
        auto c=config();c.enabled=false;ModbusDisplacementSensor disabled(c,adapter);
        QSignalSpy reads(&disabled,&IDisplacementSensor::displacementRead);
        disabled.requestDisplacement();emit adapter->replyReceived(1,0x37,{0,1},QDateTime::currentMSecsSinceEpoch());
        QCOMPARE(reads.size(),0);QVERIFY(!disabled.snapshot().valid);
        ModbusDisplacementSensor valid(config(),adapter);
        emit adapter->replyReceived(1,0x37,{0,1},QDateTime::currentMSecsSinceEpoch());QVERIFY(valid.snapshot().valid);
        delete adapter;QVERIFY(!valid.snapshot().valid);valid.requestDisplacement();
        ModbusDisplacementSensor absent(config(),nullptr);absent.requestDisplacement();QVERIFY(!absent.snapshot().valid);
    }
};
QTEST_GUILESS_MAIN(DisplacementTest)
#include "test_modbus_displacement.moc"
