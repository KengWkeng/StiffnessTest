#include "app/RuntimeClient.h"
#include "bench/Runtime.h"
#include <QCoreApplication>
#include <QEventLoop>
#include <QProcess>
#include <QTemporaryDir>
#include <QThread>
#include <QTimer>
#include <iostream>

int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    if (argc != 3)
        return 2;
    QTemporaryDir dir;
    if (!dir.isValid())
        return 3;
    const QString path = dir.path() + "/runtime.sock";
    QProcess service;
    service.start(argv[1], {"--fake", argv[2], "--socket", path});
    if (!service.waitForStarted(3000) || !service.waitForReadyRead(3000) ||
        !service.readAllStandardOutput().contains("FAKE_ONLY"))
        return 4;
    RuntimeClient client;
    int state = -1, reason = -1;
    double velocity = 0;
    std::uint64_t eventCount = 0;
    QObject::connect(&client, &RuntimeClient::statusChanged, &app,
                     [&](double, double v, int s, int r) {
                         state = s;
                         reason = r;
                         velocity = v;
                         ++eventCount;
                     });
    auto processFor = [&](int ms) {
        QEventLoop loop;
        QTimer::singleShot(ms, &loop, &QEventLoop::quit);
        loop.exec();
    };
    bool ok = client.open(path);
    processFor(150);
    ok = ok && client.ready() && client.move(0, .009);
    processFor(150);
    ok = ok && state == int(bench::State::Running);
    // 故意卡住GUI事件循环：通信对象与心跳均不能自行给GUI续命。
    const auto before = eventCount;
    QThread::msleep(1200);
    processFor(200);
    ok = ok && service.state() == QProcess::Running && eventCount > before &&
         state == int(bench::State::FaultLatched) && reason == int(bench::Code::LeaseExpired) &&
         velocity == 0;
    client.resetFault();
    processFor(100);
    ok = ok && state == int(bench::State::Ready);
    client.close();
    service.terminate();
    if (!service.waitForFinished(3000)) {
        service.kill();
        service.waitForFinished();
        ok = false;
    }
    if (!ok) {
        std::cerr << "Qt freeze test failed state=" << state << " reason=" << reason
                  << " velocity=" << velocity << '\n';
        return 1;
    }
    std::cout << "Qt client GUI progress freeze: service survives, lease expires, fake stops, "
                 "explicit reset passed\n";
}
