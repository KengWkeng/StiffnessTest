#include "ethercat/app_config.h"
#include "ethercat/igh_session.h"
#include "ethercat/session_log.h"

#include <QCoreApplication>
#include <QFile>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

struct ProbeStats {
    std::atomic<uint32_t> cycles{0};
    std::atomic<uint32_t> wkc_ok{0};
    std::atomic<int32_t> last_actual{0};
    std::atomic<int> last_raw0{0};
    std::atomic<int> last_raw1{0};
    std::atomic<int> io_ok_n{0};
};

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    if (argc < 2) {
        std::fprintf(stderr, "用法: stiffness_hw_nonmotion <config.json> [秒]\n");
        return 2;
    }
    int seconds = argc >= 3 ? QByteArray(argv[2]).toInt() : 6;
    if (seconds < 2) seconds = 2;
    if (seconds > 20) seconds = 20;

    QFile f(argv[1]);
    if (!f.open(QIODevice::ReadOnly)) {
        std::fprintf(stderr, "无法打开 %s\n", argv[1]);
        return 1;
    }
    AppJson cfg = load_app_json(f.readAll());
    if (!cfg.error.isEmpty()) {
        std::fprintf(stderr, "解析失败: %s\n", qPrintable(cfg.error));
        return 1;
    }
    for (auto& ax : cfg.axes) ax.allow_motion = false;
    session_log_start(qPrintable(cfg.log_dir), argv[1], "stiffness-ethercat-first-hw-probe");

    std::atomic<bool> run{true};
    std::atomic<int> phase{IGH_PHASE_START};
    std::atomic<bool> reached_op{false};
    char fail[200] = {};
    ProbeStats st;
    SpscQueue<MotionCmd, 32> cmds;
    IghHooks hooks;
    hooks.log = [](void*, const char* t) { if (t) std::fprintf(stderr, "%s\n", t); };
    hooks.ctx = &st;
    hooks.run = &run;
    hooks.phase = &phase;
    hooks.fail_reason = fail;
    hooks.fail_reason_n = 200;
    hooks.cmds = &cmds;
    hooks.publish = [](void* ctx, const BusSnapshot& s) {
        auto* st = static_cast<ProbeStats*>(ctx);
        st->cycles.store(s.cycle);
        if (s.exchange_ok) st->wkc_ok.fetch_add(1, std::memory_order_relaxed);
        st->last_actual.store(s.actual[0]);
        if (s.io_on && s.force_ok[0] && s.force_ok[1] && s.exchange_ok) {
            st->io_ok_n.fetch_add(1, std::memory_order_relaxed);
            st->last_raw0.store((int)s.force_raw[0]);
            st->last_raw1.store((int)s.force_raw[1]);
        }
    };

    std::thread th([&]() {
        int rc = igh_session_main(cfg, hooks);
        if (rc == -2) {
            session_log_line(LOG_ERROR, "probe", "-", "未链接 IgH");
            phase.store(IGH_PHASE_FAILED);
        }
        run.store(false);
    });

    auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(seconds)) {
        session_log_drain();
        if (phase.load() == IGH_PHASE_OPERATIONAL) reached_op.store(true);
        if (phase.load() == IGH_PHASE_FAILED) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    run.store(false);
    th.join();
    session_log_drain();
    std::printf("phase=%d cycles=%u wkc_ok_publishes=%u actual0=%d io_ok=%d raw0=%d raw1=%d fail=%s log=%s\n",
                phase.load(), st.cycles.load(), st.wkc_ok.load(), st.last_actual.load(),
                st.io_ok_n.load(), st.last_raw0.load(), st.last_raw1.load(),
                fail[0] ? fail : "-", session_log_path());
    session_log_close();
    return (reached_op.load() && phase.load() != IGH_PHASE_FAILED) ? 0 : 1;
}
