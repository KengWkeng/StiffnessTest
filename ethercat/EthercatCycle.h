#ifndef STIFFNESS_ETHERCAT_CYCLE_H
#define STIFFNESS_ETHERCAT_CYCLE_H

#include "app_config.h"
#include "bus_snapshot.h"
#include "cycle_core.h"
#include "spsc.h"

#include <QObject>
#include <QTimer>
#include <atomic>
#include <thread>

/* GUI 线程上的对象。周期循环在 std::thread 里，不调用 Qt。 */
class EthercatCycle : public QObject {
    Q_OBJECT
public:
    explicit EthercatCycle(QObject* parent = nullptr);
    ~EthercatCycle() override;

    bool start(const AppJson& cfg);
    void stopJoin();
    /* 仅在线程启动前注入。未运行使能时才能由命令切到该律。 */
    void setCustomLaw(CustomLaw law);
    bool submit(const MotionCmd& cmd);
    bool latest(BusSnapshot& out);
    bool simMode() const { return m_sim.load(); }
    uint32_t epoch() const { return m_epoch.load(); }

signals:
    void snapshotTick();
    void logLine(QString text);

private:
    void threadMain();
    void publish(const BusSnapshot& s);
    void pushNote(const char* text);

    AppJson m_cfg;
    SpscQueue<MotionCmd, 32> m_cmds;
    TripleBuffer<BusSnapshot> m_snap;
    std::atomic<bool> m_run{false};
    std::atomic<bool> m_sim{true};
    std::atomic<uint32_t> m_epoch{1};
    std::atomic<uint32_t> m_seq{1};
    std::thread m_thread;
    QTimer m_ui;
    CustomLaw m_custom{};
    char m_notes[4][160] = {};
    std::atomic<uint32_t> m_note_pub{0};
    uint32_t m_note_seen = 0;
};

#endif
