#ifndef STIFFNESS_CYCLE_CORE_H
#define STIFFNESS_CYCLE_CORE_H

#include "cia402.h"
#include "trajectory.h"

#include <cstdint>

enum MotionCmdType {
    CMD_ABSOLUTE = 1,
    CMD_DELTA = 2,
    CMD_ENABLE = 3,
    CMD_DISABLE = 4,
    CMD_SWITCH_LAW = 5
};

struct MotionCmd {
    uint32_t epoch = 0;
    uint32_t seq = 0;
    uint64_t deadline_ns = 0;
    uint8_t type = 0;
    uint8_t axis_mask = 0;
    int32_t value[2] = {0, 0};
    uint8_t law_id = 0;
};

enum CmdAck {
    ACK_APPLIED = 1,
    ACK_EXPIRED = 2,
    ACK_OLD_EPOCH = 3,
    ACK_REJECTED = 4
};

struct CmdResult {
    uint32_t seq = 0;
    CmdAck ack = ACK_REJECTED;
};

struct AxisRuntime {
    bool enabled = false;
    bool present = false;
    bool mode_confirmed = false;
    bool dc_ready = false;
    bool custom_law = false;
    Cia402Fsm fsm{};
    AxisTrack track{};
    TrackLimits limits{};
    int32_t desired_goal = 0;
    int32_t previous_emitted = 0;
    int32_t actual = 0;
    uint16_t statusword = 0x0040;
    bool operation_requested = false;
    bool allow_motion = true;
};

struct CustomLaw {
    void (*reset)(void* ctx, const int32_t actual[2]) noexcept = nullptr;
    /* 写入 goal_counts[i]（仅 mask 位）。返回后仍经过统一限幅。 */
    void (*step)(void* ctx, const int32_t actual[2], double goal_counts[2]) noexcept = nullptr;
    void* ctx = nullptr;
};

struct PdoWrite {
    bool live = false;
    uint16_t controlword = 0;
    int32_t target = 0;
    uint16_t probe = 0;
    bool goal_ok = false;
};

struct CycleStepResult {
    PdoWrite axis[2];
    CmdResult results[8];
    int nresults = 0;
};

/* 从队列取出的命令已经由调用方过滤掉满队列。这里处理过期、旧 epoch 和一次消费。 */
void cycle_apply_cmds(AxisRuntime axis[2], const MotionCmd* cmds, int ncmds,
                      uint32_t epoch, uint64_t now_ns, CustomLaw custom, CycleStepResult& out);

/* 一个周期：CiA402、轨迹或自定义律、量化。不写 PDO 指针。 */
void cycle_emit(AxisRuntime axis[2], double dt_s, uint32_t elapsed_ms, CustomLaw custom, CycleStepResult& out);

#endif
