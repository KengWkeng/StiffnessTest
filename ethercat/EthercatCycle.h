#ifndef STIFFNESS_ETHERCAT_CYCLE_H
#define STIFFNESS_ETHERCAT_CYCLE_H

#include "app_config.h"
#include "bus_snapshot.h"
#include "cycle_core.h"
#include "spsc.h"

#include <QObject>
#include <QString>
#include <QTimer>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

/* GUI 线程上的对象。周期循环在 std::thread 里，不调用 Qt。唯一 IgH session 拥有者。 */
class EthercatCycle : public QObject {
    Q_OBJECT
public:
    explicit EthercatCycle(QObject* parent = nullptr);
    ~EthercatCycle() override;

    /* 非阻塞：启动周期线程后立即返回。重复 start 在仍运行时失败。 */
    bool start(const AppJson& cfg);
    /* 只置取消标志，不在调用线程 join，避免卡住 GUI。 */
    void requestStop();
    void stopJoin();
    bool isRunning() const { return m_run.load(); }
    bool threadJoinable() const { return m_thread.joinable(); }

    void setCustomLaw(CustomLaw law);
    bool submit(const MotionCmd& cmd, uint32_t* seq_out = nullptr);
    /* 队列满时仍能送达：周期线程优先消费该掩码。 */
    bool requestQuickStop(uint8_t axis_mask);
    void flushMotionQueue();
    bool latest(BusSnapshot& out);
    bool simMode() const { return m_sim.load(); }
    int phase() const { return m_phase.load(); }
    QString lastError() const;
    int waitForPhase(int timeout_ms);
    uint32_t epoch() const { return m_epoch.load(); }

signals:
    void snapshotTick();
    void logLine(QString text);
    void phaseChanged(int phase);
    void commandResult(uint32_t seq, uint8_t type, uint8_t ack, uint8_t reason, uint8_t axis_mask);

private:
    void threadMain();
    void publish(const BusSnapshot& s);
    void pushNote(const char* text);
    void fillSnap(BusSnapshot& snap, AxisRuntime runtime[2], LinearRuntime* linear, bool sim);
    void pushCmdResults(const CmdResult* r, int n);
    void drainCmdResults();

    AppJson m_cfg;
    SpscQueue<MotionCmd, 32> m_cmds;
    SpscQueue<CmdResult, 32> m_results;
    TripleBuffer<BusSnapshot> m_snap;
    std::atomic<bool> m_run{false};
    std::atomic<bool> m_sim{false};
    std::atomic<int> m_phase{0};
    char m_fail[240] = {};
    std::mutex m_phase_mu;
    std::condition_variable m_phase_cv;
    std::atomic<uint32_t> m_epoch{1};
    std::atomic<uint32_t> m_seq{1};
    std::atomic<uint8_t> m_qs_mask{0};
    std::thread m_thread;
    QTimer m_ui;
    CustomLaw m_custom{};
    char m_notes[4][160] = {};
    std::atomic<uint32_t> m_note_pub{0};
    uint32_t m_note_seen = 0;
    int m_last_emitted_phase = -1;
};

#endif
