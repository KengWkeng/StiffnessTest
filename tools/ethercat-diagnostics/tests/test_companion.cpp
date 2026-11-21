// 全部数值均为TEST_SIMULATION；仅QCoreApplication，不创建窗口、不启动外部进程。
#include "config/ConfigurationDocument.h"
#include "diagnostics/DiagnosticController.h"
#include <QCoreApplication>
#include <QEventLoop>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <QTimer>
#include <atomic>
#include <cstdlib>
#include <iostream>
#include <memory>

static int checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { std::cerr << "FAIL " << __LINE__ << ": " << #x << '\n'; std::exit(1); } } while (0)
static bool until(const std::function<bool()> &condition, int timeout = 5000)
{
    if (condition()) return true;
    QEventLoop loop;
    QTimer poll, watchdog;
    poll.setInterval(1);
    watchdog.setSingleShot(true);
    QObject::connect(&poll, &QTimer::timeout, &loop, [&] { if (condition()) loop.quit(); });
    QObject::connect(&watchdog, &QTimer::timeout, &loop, &QEventLoop::quit);
    poll.start(); watchdog.start(timeout); loop.exec();
    return condition();
}
static QByteArray read(const QString &path)
{
    QFile file(path); CHECK(file.open(QIODevice::ReadOnly)); return file.readAll();
}
struct State {
    std::atomic<int> requests{0}, cancelled{0}, destroyed{0};
    std::atomic<bool> wrongThread{false};
    QThread *gui = nullptr;
    int delay = 1, cancelDelay = 0;
    bool fail = false;
};
class Fake final : public raw_diagnostic::Transport {
public:
    explicit Fake(std::shared_ptr<State> state) : state(std::move(state))
    { if (QThread::currentThread() == this->state->gui) this->state->wrongThread = true; }
    ~Fake() override { if (QThread::currentThread() != thread()) state->wrongThread = true; ++state->destroyed; }
    bool busy() const override { return pending; }
    void cancel() override {
        checkThread(); ++generation; ++state->cancelled;
        if (pending && state->cancelDelay)
            QTimer::singleShot(state->cancelDelay, this, [this] { pending = false; });
        else pending = false;
    }
    void request(const raw_diagnostic::Command &c, int, Done done) override
    {
        checkThread(); if (pending) state->wrongThread = true;
        pending = true; ++state->requests; const auto token = generation;
        QTimer::singleShot(state->delay, this, [this, token, c, done] {
            if (token != generation) return;
            pending = false;
            if (state->fail) { done({false, {}, "TEST_SIMULATION injected failure"}); return; }
            if (c.kind == raw_diagnostic::Command::Slaves)
                done({true, "0  0:0  PREOP  +  TEST_SIMULATION\n1  0:1  PREOP  +  TEST_SIMULATION\n", {}});
            else if (c.kind == raw_diagnostic::Command::Identity) {
                const quint32 identities[]{0xb95, 0, 0x01010116, 0};
                const auto value = identities[c.subIndex - 1];
                done({true, QString("0x%1 %2\n").arg(value, 8, 16, QChar('0')).arg(value).toLatin1(), {}});
            } else done({true, c.subIndex == 1 ? QByteArray("0x007b 123\n") : QByteArray("0x01c8 456\n"), {}});
        });
    }
private:
    void checkThread() { if (QThread::currentThread() != thread() || thread() == state->gui) state->wrongThread = true; }
    std::shared_ptr<State> state;
    bool pending = false;
    quint64 generation = 0;
};
static DiagnosticTransportFactory factory(const std::shared_ptr<State> &state)
{ return [state] { return new Fake(state); }; }
static void verifyWorkerDestroyed(const std::shared_ptr<const DiagnosticLifetimeEvidence> &evidence,
                                  const char *context)
{
    // 仅在join成功后读取QPointer，避免与worker销毁并发读。
    const int destroyed = evidence->destroyedCount.load();
    const bool null = evidence->worker.isNull();
    CHECK(destroyed==1 && null);
    std::cout << "WORKER_DESTROYED_EVIDENCE context=" << context
              << " destroyedCount=" << destroyed << " QPointerNull=" << null << '\n';
}
static void shutdown(DiagnosticController &controller)
{
    const auto evidence = controller.lifetimeEvidence();
    controller.shutdown(); CHECK(until([&] { return controller.isShutdown(); }));
    verifyWorkerDestroyed(evidence,"async-joined");
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    CHECK(argc == 2);
    QTemporaryDir directory;
    CHECK(directory.isValid());
    QString error;
    ConfigurationDocument document;
    CHECK(document.load(argv[1], error));
    CHECK(!document.isModified());
    const auto original = document.inventory().document;
    CHECK(!document.load(directory.filePath("missing.json"), error));
    CHECK(document.inventory().document == original);
    auto root = original;
    root["rawDiagnostic"] = QJsonObject{{"transport", "igh_cli_sdo_readonly"}, {"executable", "/usr/bin/ethercat"},
        {"strategy", "sequential_sdo_diagnostic"}, {"pollIntervalMs", 5}, {"processTimeoutMs", 100},
        {"maxTransactionMs", 3000}, {"signalIds", QJsonArray{"force_left", "force_right"}}};
    const auto input = directory.filePath("TEST_SIMULATION-input.json");
    { QFile file(input); CHECK(file.open(QIODevice::WriteOnly | QIODevice::NewOnly));
      const auto data = QJsonDocument(root).toJson(); CHECK(file.write(data) == data.size()); }
    CHECK(document.load(input, error));
    auto planning = document.inventory().document["axes"].toArray()[0].toObject()["planning"].toObject();
    const auto axes = document.inventory().document["axes"].toArray();
    const auto axisId = axes[0].toObject()["id"].toString();
    auto invalid = planning; invalid["kind"] = "unknown";
    CHECK(!document.setPlanning(axisId, invalid, error));
    CHECK(!document.setPlanning("missing", planning, error));
    CHECK(document.setPlanning(axisId, planning, error));
    CHECK(document.isModified());
    CHECK(!document.saveAs(input, error));
    CHECK(read(input) == QJsonDocument(root).toJson());
    CHECK(document.saveAs(directory.filePath("saved.json"), error));
    CHECK(!document.isModified());
    document.setLocked(true);
    CHECK(!document.load(input, error));
    CHECK(!document.saveAs(directory.filePath("locked.json"), error));
    CHECK(!document.setPlanning(axisId, planning, error));
    document.setLocked(false);

    auto state = std::make_shared<State>(); state->gui = QThread::currentThread();
    const auto events = directory.filePath("events/TEST_SIMULATION.log");
    const auto csv = directory.filePath("TEST_SIMULATION.csv");
    DiagnosticController controller(factory(state), events);
    CHECK(until([&] { return controller.isLogReady(); }));
    CHECK(state->requests == 0); // 初始化、配置加载和日志窗订阅均不自动采集。
    QVector<raw_diagnostic::Sample> samples;
    int viewerNotifications = 0;
    QObject viewer;
    QObject::connect(&controller, &DiagnosticController::logRecord, &viewer, [&](const QString &) { ++viewerNotifications; });
    QObject::connect(&controller, &DiagnosticController::sampleAvailable, &app, [&](const raw_diagnostic::Sample &s) { samples << s; });
    CHECK(controller.start(&document, csv, error));
    CHECK(document.isLocked());
    CHECK(!document.load(input, error));
    CHECK(!controller.start(&document, directory.filePath("second.csv"), error));
    CHECK(until([&] { return samples.size() >= 2; }));
    CHECK(samples[0].raw && *samples[0].raw == 123);
    CHECK(samples[1].raw && *samples[1].raw == 456);
    CHECK(samples[0].channel.channelIndex == 0 && samples[1].channel.channelIndex == 1);
    CHECK(viewerNotifications > 0);
    // 日志查看器只订阅；模拟关闭后不停止文件落盘或后台采集。
    QObject::disconnect(&controller, nullptr, &viewer, nullptr);
    controller.recordEvent("TEST_SIMULATION viewer detached, file must continue");
    CHECK(until([&] { return samples.size() >= 4; }));
    controller.stop();
    CHECK(until([&] { return !controller.isRunning(); }));
    CHECK(!document.isLocked());
    CHECK(read(csv).contains("TEST_SIMULATION"));
    CHECK(read(csv).contains("cyclicFeedbackValid,transportSource"));
    CHECK(read(csv).contains("\"false\",\"true\",\"unknown\",\"\",\"false\""));
    CHECK(read(events).contains("viewer detached"));
    CHECK(state->cancelled > 0);
    CHECK(controller.start(&document, csv, error)); // 异步新建失败，不能覆盖已有记录。
    CHECK(until([&] { return !controller.isRunning(); }));
    CHECK(!document.isLocked());
    for (int i = 0; i < 400; ++i) controller.recordEvent(QString("TEST_SIMULATION drain %1").arg(i));
    shutdown(controller);
    CHECK(read(events).contains("TEST_SIMULATION drain 399"));
    CHECK(state->destroyed == 1 && !state->wrongThread);
    CHECK(!controller.start(&document, directory.filePath("late.csv"), error));

    // 在途传输取消、晚到回调隔离；慢fake不会阻塞主线程心跳。
    auto slow = std::make_shared<State>(); slow->gui = QThread::currentThread(); slow->delay = 1000; slow->cancelDelay = 20;
    DiagnosticController pending(factory(slow), directory.filePath("pending.log"));
    CHECK(until([&] { return pending.isLogReady(); }));
    CHECK(pending.start(&document, directory.filePath("pending.csv"), error));
    CHECK(until([&] { return slow->requests > 0; }));
    int beats = 0; QTimer heartbeat;
    QObject::connect(&heartbeat, &QTimer::timeout, &app, [&] { ++beats; }); heartbeat.start(1);
    CHECK(until([&] { return beats >= 5; }));
    shutdown(pending); heartbeat.stop();
    CHECK(slow->cancelled > 0 && slow->destroyed == 1 && !slow->wrongThread);
    CHECK(!document.isLocked());

    auto failing = std::make_shared<State>(); failing->gui = QThread::currentThread(); failing->fail = true;
    DiagnosticController failure(factory(failing), directory.filePath("failure.log"));
    CHECK(until([&] { return failure.isLogReady(); }));
    CHECK(failure.start(&document, directory.filePath("failure.csv"), error));
    CHECK(until([&] { return !failure.isRunning(); }));
    CHECK(read(directory.filePath("failure.csv")).contains("injected failure"));
    shutdown(failure);

    auto noLogState = std::make_shared<State>(); noLogState->gui = QThread::currentThread();
    DiagnosticController noLog(factory(noLogState), input + "/impossible.log");
    int noLogNotifications = 0;
    QObject::connect(&noLog, &DiagnosticController::logReadyChanged, &app, [&](bool) { ++noLogNotifications; });
    CHECK(until([&] { return noLogNotifications > 0; }));
    CHECK(!noLog.isLogReady());
    CHECK(!noLog.start(&document, directory.filePath("nolog.csv"), error));
    CHECK(noLogState->requests == 0);
    shutdown(noLog);

    // 文档提前销毁不能留下悬空锁或继续读取。
    auto orphan = std::make_shared<State>(); orphan->gui = QThread::currentThread(); orphan->delay = 1000;
    DiagnosticController orphanController(factory(orphan), directory.filePath("orphan.log"));
    CHECK(until([&] { return orphanController.isLogReady(); }));
    auto *temporaryDocument = new ConfigurationDocument;
    CHECK(temporaryDocument->load(input, error));
    CHECK(orphanController.start(temporaryDocument, directory.filePath("orphan.csv"), error));
    CHECK(until([&] { return orphan->requests > 0; }));
    delete temporaryDocument;
    CHECK(until([&] { return !orphanController.isRunning(); }));
    shutdown(orphanController);
    CHECK(orphan->cancelled > 0 && orphan->destroyed == 1 && !orphan->wrongThread);

    // 无主事件循环也能排空并join：构造后立即普通delete，不走任何窗口closeEvent。
    auto directState = std::make_shared<State>(); directState->gui = QThread::currentThread();
    auto *direct = new DiagnosticController(factory(directState), directory.filePath("direct-delete.log"));
    for (int i=0;i<200;++i) direct->recordEvent(QString("TEST_SIMULATION direct tail %1").arg(i));
    const auto directEvidence = direct->lifetimeEvidence();
    delete direct;
    verifyWorkerDestroyed(directEvidence,"immediate-delete-no-loop");
    CHECK(directState->destroyed==1 && !directState->wrongThread);
    CHECK(read(directory.filePath("direct-delete.log")).contains("direct tail 199"));

    // 在途异步取消后普通对象销毁；delete期间不泵GUI事件。
    auto deleteState = std::make_shared<State>(); deleteState->gui=QThread::currentThread();
    deleteState->delay=1000; deleteState->cancelDelay=30;
    auto *inFlight = new DiagnosticController(factory(deleteState),directory.filePath("delete-in-flight.log"));
    CHECK(until([&]{return inFlight->isLogReady();}));
    CHECK(inFlight->start(&document,directory.filePath("delete-in-flight.csv"),error));
    CHECK(until([&]{return deleteState->requests>0;}));
    inFlight->recordEvent("TEST_SIMULATION before destructor");
    const auto inFlightEvidence = inFlight->lifetimeEvidence();
    delete inFlight;
    verifyWorkerDestroyed(inFlightEvidence,"in-flight-delete");
    CHECK(deleteState->cancelled>0 && deleteState->destroyed==1 && !deleteState->wrongThread);
    CHECK(!document.isLocked());
    CHECK(read(directory.filePath("delete-in-flight.log")).contains("before destructor"));

    // 显式有界join不依赖主事件循环派发finished，超时可报告后重试，不无限wait。
    auto joinState = std::make_shared<State>(); joinState->gui=QThread::currentThread();
    DiagnosticController joiner(factory(joinState),directory.filePath("join-no-loop.log"));
    joiner.recordEvent("TEST_SIMULATION explicit join tail");
    const auto joinEvidence = joiner.lifetimeEvidence();
    CHECK(joiner.shutdownAndWait(3000));
    verifyWorkerDestroyed(joinEvidence,"explicit-join-no-loop");
    CHECK(joiner.isShutdown() && joinState->destroyed==1 && !joinState->wrongThread);
    CHECK(read(directory.filePath("join-no-loop.log")).contains("explicit join tail"));

    auto boundedState = std::make_shared<State>(); boundedState->gui=QThread::currentThread();
    boundedState->delay=1000; boundedState->cancelDelay=100;
    DiagnosticController bounded(factory(boundedState),directory.filePath("bounded.log"));
    CHECK(until([&]{return bounded.isLogReady();}));
    CHECK(bounded.start(&document,directory.filePath("bounded.csv"),error));
    CHECK(until([&]{return boundedState->requests>0;}));
    CHECK(!bounded.shutdownAndWait(0));
    CHECK(!bounded.start(&document,directory.filePath("after-timeout.csv"),error));
    const auto boundedEvidence = bounded.lifetimeEvidence();
    CHECK(bounded.shutdownAndWait(3000));
    verifyWorkerDestroyed(boundedEvidence,"timeout-false-then-joined");
    CHECK(boundedState->destroyed==1 && !boundedState->wrongThread && !document.isLocked());

    // 默认控制器必须使用显式DisabledTransport，不依赖真实CLI的下层开关兜底。
    DiagnosticController disabled(directory.filePath("disabled.log"));
    CHECK(until([&]{return disabled.isLogReady();}));
    CHECK(disabled.start(&document,directory.filePath("disabled.csv"),error));
    CHECK(until([&]{return !disabled.isRunning();}));
    CHECK(read(directory.filePath("disabled.log")).contains("DISABLED"));
    CHECK(read(directory.filePath("disabled.csv")).contains("DisabledTransport"));
    CHECK(disabled.shutdownAndWait(3000));

    // 默认CLI对象也在发起进程前拒绝，不使用任何真实可执行程序作替身。
    raw_diagnostic::CliTransport cli("/usr/bin/ethercat");
    bool rejected = false;
    cli.request({}, 100, [&](raw_diagnostic::Reply reply) { rejected = !reply.ok && reply.error.contains("离线"); });
    CHECK(until([&] { return rejected; }));
    CHECK(!cli.busy());
    std::cout << checks << " companion assertions passed (TEST_SIMULATION; QCoreApplication only)\n";
}
