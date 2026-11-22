#ifndef STIFFNESS_IGH_SESSION_H
#define STIFFNESS_IGH_SESSION_H

#include "app_config.h"
#include "bus_snapshot.h"
#include "cycle_core.h"
#include "spsc.h"

#include <atomic>
#include <functional>

struct IghHooks {
    /* 非实时日志，由周期线程写入定长缓冲，GUI 再打印。 */
    void (*log)(void* ctx, const char* text);
    void* ctx;
    std::atomic<bool>* run;
    SpscQueue<MotionCmd, 32>* cmds;
    void (*publish)(void* ctx, const BusSnapshot& snap);
    CustomLaw custom{};
};

/* 返回 0 表示线程应退出。没有 IgH 时返回 -2，调用方改走模拟域。 */
int igh_session_main(const AppJson& cfg, IghHooks hooks);

#endif
