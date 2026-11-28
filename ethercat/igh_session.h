#ifndef STIFFNESS_IGH_SESSION_H
#define STIFFNESS_IGH_SESSION_H

#include "app_config.h"
#include "bus_snapshot.h"
#include "cycle_core.h"
#include "spsc.h"

#include <atomic>
#include <functional>

enum IghPhase {
    IGH_PHASE_START = 0,
    IGH_PHASE_CYCLING = 1,
    IGH_PHASE_OPERATIONAL = 2,
    IGH_PHASE_FAILED = 3,
    IGH_PHASE_STOPPED = 4
};

struct IghHooks {
    /* 仅在进入周期循环前调用。循环内只用 rt_log_push。 */
    void (*log)(void* ctx, const char* text);
    void* ctx;
    std::atomic<bool>* run;
    std::atomic<int>* phase;
    char* fail_reason;
    int fail_reason_n;
    SpscQueue<MotionCmd, 32>* cmds;
    void (*publish)(void* ctx, const BusSnapshot& snap);
    void (*push_results)(void* ctx, const CmdResult* r, int n) = nullptr;
    CustomLaw custom{};
    uint32_t epoch = 1;
    std::atomic<uint8_t>* qs_mask = nullptr;
};


/* 返回 0 表示线程应退出。没有 IgH 时返回 -2，调用方改走模拟域。失败返回 1。 */
int igh_session_main(const AppJson& cfg, IghHooks hooks);

#endif
