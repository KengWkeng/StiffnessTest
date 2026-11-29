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
    CMD_SWITCH_LAW = 5,
    CMD_QUICKSTOP = 6,
    CMD_CLEAR_QUICKSTOP = 7,
    CMD_SET_ZERO = 8,
    CMD_LINEAR_PP = 9,
    CMD_LINEAR_JOG = 10,
    CMD_LINEAR_SET_ZERO = 11
};

enum {
    SERVO_AXIS_MASK = 0x03,
    LINEAR_AXIS_BIT = 0x04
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
    ACK_APPLIED = 1,     /* 本周期已写入状态机 / 锁存 */
    ACK_EXPIRED = 2,
    ACK_OLD_EPOCH = 3,
    ACK_REJECTED = 4,
    ACK_TIMEOUT = 5,     /* 等待 statusword 确认超时（由会话层填写） */
    ACK_CONFIRMED = 6    /* statusword 已确认（由会话层填写） */
};

enum CmdRejectReason : uint8_t {
    REJ_NONE = 0,
    REJ_NOT_PRESENT = 1,
    REJ_AXIS_DISABLED = 2,
    REJ_MODE = 3,
    REJ_DC = 4,
    REJ_ALLOW_MOTION = 5,
    REJ_QS_LATCHED = 6,
    REJ_NOT_ENABLED = 7, /* 运动命令要求已请求或已进入 Operation Enabled */
    REJ_FAULT = 8,
    REJ_OVERFLOW = 9,
    REJ_BAD_TYPE = 10,
    REJ_MASK = 11,
    REJ_CURRENT = 12, /* 直线轴 0x2000 峰值电流未配置或无效 */
    REJ_SOFT_LIMIT = 13
};

struct CmdResult {
    uint32_t seq = 0;
    CmdAck ack = ACK_REJECTED;
    uint8_t type = 0;
    uint8_t axis_mask = 0;
    uint8_t reason = REJ_NONE;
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
    bool qs_latched = false;
    bool qs_sdo_want = false;
    bool qs_sdo_sent = false;
    bool qs_sdo_ok = false;
    bool qs_sw_active_seen = false;
    bool qs_complete_seen = false;
    uint16_t qs_hold_cw = 0x0002;
    uint32_t pending_seq = 0;
    uint8_t pending_type = 0;
    uint64_t pending_since_ns = 0;
    int at_target_streak = 0;
    bool move_outstanding = false;
    int direction = 1;
    int32_t zero = 0;
    bool have_zero = false;
    bool follow_master = false;
    bool was_op = false;
    /* 原地 CSP 使能：冻结 0x607A，在 Switched on 上停留后再发 0x000F。 */
    bool target_frozen = false;
    int32_t frozen_target = 0;
    uint32_t enable_dwell_ms = 0;
    bool enable_dwell_ready = false;
    uint32_t enable_of_ms = 0;
    uint32_t enable_persist_ms = 0;
    int32_t enable_dwell_min = 0;
    int32_t enable_dwell_max = 0;
    uint32_t move_seq = 0;
    uint32_t zero_seq = 0;
};

/* 单一虚拟主轴：相对零点的理想指令位置 s(t)，同周期映射到已启用轴。 */
struct VirtualMaster {
    AxisTrack track{};
    TrackLimits limits{};
    int32_t s_cmd = 0;
    int32_t s_goal = 0;
    bool aligned = false;
    bool move_outstanding = false;
    uint8_t move_mask = 0;
};

struct CustomLaw {
    void (*reset)(void* ctx, const int32_t actual[2]) noexcept = nullptr;
    /* 写入 goal_counts[i]（仅 mask 位）。返回后仍经过统一限幅。 */
    void (*step)(void* ctx, const int32_t actual[2], double goal_counts[2]) noexcept = nullptr;
    void* ctx = nullptr;
};

enum {
    LINEAR_MODE_PP = 1,
    LINEAR_MODE_PV = 3
};

struct LinearRuntime {
    bool enabled = false;
    bool present = false;
    bool allow_motion = false;
    bool dc_ready = false;
    bool peak_current_ok = false;
    int peak_current_01a = 0;
    Cia402Fsm fsm{};
    int8_t desired_mode = LINEAR_MODE_PP;
    int8_t actual_mode = 0;
    bool mode_confirmed = false;
    int32_t actual = 0;
    int32_t target_pos = 0;
    int32_t profile_vel = 50000;
    int32_t profile_acc = 4000;
    int32_t profile_dec = 4000;
    int32_t jog_vel = 0;       /* 有符号 P/s，0=非 JOG */
    bool halt = false;
    uint16_t statusword = 0x0040;
    uint16_t error_code = 0;
    bool operation_requested = false;
    bool qs_latched = false;
    bool qs_sdo_want = false;
    bool qs_sdo_sent = false;
    bool qs_sdo_ok = false;
    int direction = 1;
    int32_t zero = 0;
    bool have_zero = false;
    int32_t soft_fwd = 100000; /* 相对软件零点的计数 */
    int32_t soft_rev = -100000;
    int32_t max_speed = 50000;
    int32_t jog_speed = 10000;
    int pp_phase = 0; /* 0 空闲，1 先发 bit4=0，2 发 bit4 上升沿，3 保持 */
    bool move_outstanding = false;
    int at_target_streak = 0;
    uint32_t move_seq = 0;
    uint32_t zero_seq = 0;
    uint32_t pending_seq = 0;
    uint8_t pending_type = 0;
    uint64_t pending_since_ns = 0;
};

struct LinearPdoWrite {
    bool live = false;
    uint16_t controlword = 0;
    int32_t target_pos = 0;
    uint32_t profile_vel = 0;
    uint32_t profile_acc = 0;
    uint32_t profile_dec = 0;
    int32_t target_vel = 0;
    int8_t mode = LINEAR_MODE_PP;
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
    LinearPdoWrite linear;
    CmdResult results[8];
    int nresults = 0;
};

const char* cmd_type_name(uint8_t type);
const char* cmd_ack_name(CmdAck ack);
const char* cmd_reject_name(uint8_t reason);
const char* cia402_state_name(Cia402State state);

/* 从队列取出的命令已经由调用方过滤掉满队列。这里处理过期、旧 epoch 和一次消费。 */
void cycle_apply_cmds(AxisRuntime axis[2], const MotionCmd* cmds, int ncmds,
                      uint32_t epoch, uint64_t now_ns, CustomLaw custom, CycleStepResult& out,
                      VirtualMaster* master = nullptr, LinearRuntime* linear = nullptr);

/* 一个周期：CiA402、单一虚拟主轴或单轴轨迹、量化。不写 PDO 指针。 */
void cycle_emit(AxisRuntime axis[2], double dt_s, uint32_t elapsed_ms, CustomLaw custom, CycleStepResult& out,
                VirtualMaster* master = nullptr, LinearRuntime* linear = nullptr);

void cycle_observe_status(AxisRuntime axis[2], uint64_t now_ns, uint64_t confirm_timeout_ns, CycleStepResult& out,
                         LinearRuntime* linear = nullptr);

void linear_init(LinearRuntime& L);
void linear_sim_follow(LinearRuntime& L, const LinearPdoWrite& w, double dt_s);
void linear_update_mode(LinearRuntime& L, int8_t actual_mode);
bool linear_in_target_window(const LinearRuntime& L, int32_t tol_counts);
bool linear_target_reached(const LinearRuntime& L, int need_streak);
int32_t linear_rel_s(const LinearRuntime& L, bool& ok);

bool axis_in_target_window(const AxisRuntime& a, int32_t tol_counts);
void cycle_update_target_flags(AxisRuntime axis[2], int32_t tol_counts, int need_streak);
bool axis_target_reached(const AxisRuntime& a, int need_streak);

#endif
