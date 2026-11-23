#include "cycle_core.h"

#include <cmath>
#include <cstdint>
#include <cstring>

namespace {

bool overflow_i32(double v, int32_t& out)
{
    if (!std::isfinite(v)) return false;
    if (v > 2147483647.0 || v < -2147483648.0) return false;
    out = (int32_t)std::llround(v);
    return true;
}

void push_ack(CycleStepResult& out, const MotionCmd& c, CmdAck ack, uint8_t reason)
{
    if (out.nresults >= 8) return;
    out.results[out.nresults].seq = c.seq;
    out.results[out.nresults].ack = ack;
    out.results[out.nresults].type = c.type;
    out.results[out.nresults].axis_mask = c.axis_mask;
    out.results[out.nresults].reason = reason;
    out.nresults++;
}

void push_raw(CycleStepResult& out, uint32_t seq, uint8_t type, uint8_t mask, CmdAck ack, uint8_t reason)
{
    if (out.nresults >= 8) return;
    out.results[out.nresults].seq = seq;
    out.results[out.nresults].ack = ack;
    out.results[out.nresults].type = type;
    out.results[out.nresults].axis_mask = mask;
    out.results[out.nresults].reason = reason;
    out.nresults++;
}

bool axis_operation(const AxisRuntime& a)
{
    return cia402_state_from_statusword(a.statusword) == CIA402_OPERATION_ENABLED;
}

bool axis_fault(const AxisRuntime& a)
{
    Cia402State st = cia402_state_from_statusword(a.statusword);
    return st == CIA402_FAULT || st == CIA402_FAULT_REACTION;
}

} // namespace

const char* cmd_type_name(uint8_t type)
{
    switch (type) {
    case CMD_ABSOLUTE: return "ABS";
    case CMD_DELTA: return "DELTA";
    case CMD_ENABLE: return "ENABLE";
    case CMD_DISABLE: return "DISABLE";
    case CMD_SWITCH_LAW: return "LAW";
    case CMD_QUICKSTOP: return "QUICKSTOP";
    case CMD_CLEAR_QUICKSTOP: return "CLEAR_QS";
    default: return "UNK";
    }
}

const char* cmd_ack_name(CmdAck ack)
{
    switch (ack) {
    case ACK_APPLIED: return "applied";
    case ACK_EXPIRED: return "expired";
    case ACK_OLD_EPOCH: return "old-epoch";
    case ACK_REJECTED: return "rejected";
    case ACK_TIMEOUT: return "timeout";
    case ACK_CONFIRMED: return "confirmed";
    default: return "unknown";
    }
}

const char* cmd_reject_name(uint8_t reason)
{
    switch (reason) {
    case REJ_NONE: return "-";
    case REJ_NOT_PRESENT: return "轴未在线";
    case REJ_AXIS_DISABLED: return "配置未启用该轴";
    case REJ_MODE: return "未确认CSP(0x6061)";
    case REJ_DC: return "未配置DC";
    case REJ_ALLOW_MOTION: return "allowMotion=0";
    case REJ_QS_LATCHED: return "快停锁存中";
    case REJ_NOT_ENABLED: return "未使能，不能运动";
    case REJ_FAULT: return "故障态，不自动复位";
    case REJ_OVERFLOW: return "目标溢出";
    case REJ_BAD_TYPE: return "未知命令";
    case REJ_MASK: return "轴掩码无效";
    default: return "拒绝";
    }
}

const char* cia402_state_name(Cia402State state)
{
    switch (state) {
    case CIA402_NOT_READY: return "NotReady";
    case CIA402_SWITCH_ON_DISABLED: return "SwitchOnDisabled";
    case CIA402_READY: return "ReadyToSwitchOn";
    case CIA402_SWITCHED_ON: return "SwitchedOn";
    case CIA402_OPERATION_ENABLED: return "OperationEnabled";
    case CIA402_QUICK_STOP: return "QuickStopActive";
    case CIA402_FAULT_REACTION: return "FaultReaction";
    case CIA402_FAULT: return "Fault";
    default: return "Unknown";
    }
}

bool axis_in_target_window(const AxisRuntime& a, int32_t tol_counts)
{
    int64_t d = (int64_t)a.actual - (int64_t)a.desired_goal;
    if (d < 0) d = -d;
    return d <= (int64_t)(tol_counts < 0 ? 0 : tol_counts);
}

void cycle_apply_cmds(AxisRuntime axis[2], const MotionCmd* cmds, int ncmds,
                      uint32_t epoch, uint64_t now_ns, CustomLaw custom, CycleStepResult& out)
{
    int order[8];
    int norder = 0;
    for (int i = 0; i < ncmds && norder < 8; ++i)
        if (cmds[i].type == CMD_QUICKSTOP) order[norder++] = i;
    for (int i = 0; i < ncmds && norder < 8; ++i)
        if (cmds[i].type != CMD_QUICKSTOP) order[norder++] = i;
    for (int oi = 0; oi < norder; ++oi) {
        const MotionCmd& c = cmds[order[oi]];
        if (c.epoch != epoch) {
            push_ack(out, c, ACK_OLD_EPOCH, REJ_NONE);
            continue;
        }
        if (c.deadline_ns != 0 && now_ns > c.deadline_ns) {
            push_ack(out, c, ACK_EXPIRED, REJ_NONE);
            continue;
        }
        if ((c.axis_mask & 0x3u) == 0) {
            push_ack(out, c, ACK_REJECTED, REJ_MASK);
            continue;
        }
        uint8_t eff_mask = (uint8_t)(c.axis_mask & 0x3u);
        for (int a = 0; a < 2; ++a) {
            if ((eff_mask & (1u << a)) && (!axis[a].enabled || !axis[a].present))
                eff_mask = (uint8_t)(eff_mask & ~(1u << a));
        }
        if (eff_mask == 0) {
            push_ack(out, c, ACK_REJECTED, REJ_MASK);
            continue;
        }
        MotionCmd cmd = c;
        cmd.axis_mask = eff_mask;

        if (c.type == CMD_SWITCH_LAW) {
            bool ok = true;
            uint8_t reason = REJ_NONE;
            for (int a = 0; a < 2; ++a) {
                if ((c.axis_mask & (1u << a)) == 0) continue;
                if (!axis[a].enabled) { ok = false; reason = REJ_AXIS_DISABLED; continue; }
                if (axis[a].qs_latched) { ok = false; reason = REJ_QS_LATCHED; continue; }
                if (axis_operation(axis[a])) { ok = false; reason = REJ_NOT_ENABLED; continue; }
                axis[a].custom_law = c.law_id != 0 && custom.step != nullptr;
                if (custom.reset) {
                    int32_t act[2] = {axis[0].actual, axis[1].actual};
                    custom.reset(custom.ctx, act);
                }
            }
            push_ack(out, c, ok ? ACK_APPLIED : ACK_REJECTED, reason);
            continue;
        }

        bool ok = true;
        uint8_t reason = REJ_NONE;
        int touched = 0;
        for (int a = 0; a < 2; ++a) {
            if ((cmd.axis_mask & (1u << a)) == 0) continue;
            ++touched;
            if (!axis[a].enabled) { ok = false; reason = REJ_AXIS_DISABLED; continue; }
            if (!axis[a].present) { ok = false; reason = REJ_NOT_PRESENT; continue; }

            if (c.type == CMD_ENABLE) {
                if (axis[a].qs_latched) { ok = false; reason = REJ_QS_LATCHED; continue; }
                if (axis_fault(axis[a])) { ok = false; reason = REJ_FAULT; continue; }
                if (!axis[a].mode_confirmed) { ok = false; reason = REJ_MODE; continue; }
                if (!axis[a].dc_ready) { ok = false; reason = REJ_DC; continue; }
                if (!axis[a].allow_motion) { ok = false; reason = REJ_ALLOW_MOTION; continue; }
                axis[a].fsm.goal = CIA402_GOAL_OPERATION;
                if (!axis[a].operation_requested) {
                    axis[a].operation_requested = true;
                    track_align(axis[a].track, axis[a].actual);
                    axis[a].desired_goal = axis[a].actual;
                    axis[a].previous_emitted = axis[a].actual;
                }
                axis[a].pending_seq = c.seq;
                axis[a].pending_type = CMD_ENABLE;
                axis[a].pending_since_ns = now_ns;
            } else if (c.type == CMD_DISABLE) {
                /* 取消使能不受 allowMotion / 模式确认 / 快停锁存以外的运动门限制。 */
                axis[a].operation_requested = false;
                axis[a].move_outstanding = false;
                if (axis[a].qs_latched) {
                    /* 锁存仍在时先保持快停，直到显式解除。 */
                    axis[a].fsm.goal = CIA402_GOAL_QUICK_STOP;
                } else {
                    axis[a].fsm.goal = CIA402_GOAL_DISABLE;
                }
                axis[a].pending_seq = c.seq;
                axis[a].pending_type = CMD_DISABLE;
                axis[a].pending_since_ns = now_ns;
            } else if (c.type == CMD_QUICKSTOP) {
                axis[a].qs_latched = true;
                axis[a].qs_sdo_want = true;
                axis[a].qs_hold_cw = 0x0002;
                axis[a].operation_requested = false;
                axis[a].move_outstanding = false;
                axis[a].fsm.goal = CIA402_GOAL_QUICK_STOP;
                axis[a].pending_seq = c.seq;
                axis[a].pending_type = CMD_QUICKSTOP;
                axis[a].pending_since_ns = now_ns;
            } else if (c.type == CMD_CLEAR_QUICKSTOP) {
                axis[a].qs_latched = false;
                axis[a].qs_sdo_want = false;
                axis[a].qs_sdo_sent = false;
                axis[a].qs_sdo_ok = false;
                axis[a].qs_sw_active_seen = false;
                axis[a].qs_complete_seen = false;
                axis[a].operation_requested = false;
                axis[a].move_outstanding = false;
                axis[a].fsm.goal = CIA402_GOAL_DISABLE;
                track_align(axis[a].track, axis[a].actual);
                axis[a].desired_goal = axis[a].actual;
                axis[a].previous_emitted = axis[a].actual;
                axis[a].pending_seq = c.seq;
                axis[a].pending_type = CMD_CLEAR_QUICKSTOP;
                axis[a].pending_since_ns = now_ns;
            } else if (c.type == CMD_ABSOLUTE || c.type == CMD_DELTA) {
                if (axis[a].qs_latched) { ok = false; reason = REJ_QS_LATCHED; continue; }
                /* 运动必须先显式使能，不得凭旧状态字暗含使能。 */
                if (!axis[a].operation_requested) {
                    ok = false; reason = REJ_NOT_ENABLED; continue;
                }
                int32_t g = c.value[a];
                if (c.type == CMD_DELTA) {
                    int64_t sum = (int64_t)axis[a].desired_goal + (int64_t)c.value[a];
                    if (sum > 2147483647LL || sum < -2147483648LL) { ok = false; reason = REJ_OVERFLOW; continue; }
                    g = (int32_t)sum;
                }
                axis[a].desired_goal = g;
                track_set_goal(axis[a].track, (double)g);
                axis[a].move_outstanding = true;
                axis[a].at_target_streak = 0;
                axis[a].pending_seq = c.seq;
                axis[a].pending_type = c.type;
                axis[a].pending_since_ns = now_ns;
            } else {
                ok = false;
                reason = REJ_BAD_TYPE;
            }
        }
        if (touched == 0) { ok = false; if (reason == REJ_NONE) reason = REJ_MASK; }
        push_ack(out, c, ok ? ACK_APPLIED : ACK_REJECTED, reason);
    }
}

void cycle_emit(AxisRuntime axis[2], double dt_s, uint32_t elapsed_ms, CustomLaw custom, CycleStepResult& out)
{
    double custom_goal[2] = {0, 0};
    bool use_custom = false;
    if (custom.step && (axis[0].custom_law || axis[1].custom_law)) {
        int32_t act[2] = {axis[0].actual, axis[1].actual};
        custom_goal[0] = axis[0].desired_goal;
        custom_goal[1] = axis[1].desired_goal;
        custom.step(custom.ctx, act, custom_goal);
        use_custom = true;
    }
    for (int a = 0; a < 2; ++a) {
        PdoWrite& w = out.axis[a];
        w.live = false;
        w.probe = 0;
        w.goal_ok = false;
        if (!axis[a].enabled || !axis[a].present) continue;
        w.live = true;
        Cia402State st = cia402_state_from_statusword(axis[a].statusword);
        if (axis[a].qs_latched) {
            if (st == CIA402_SWITCH_ON_DISABLED || st == CIA402_NOT_READY || st == CIA402_FAULT)
                axis[a].fsm.goal = CIA402_GOAL_DISABLE;
            else
                axis[a].fsm.goal = CIA402_GOAL_QUICK_STOP;
        } else if (!axis[a].operation_requested) {
            axis[a].fsm.goal = CIA402_GOAL_DISABLE;
        }
        w.controlword = cia402_controlword(&axis[a].fsm, st, elapsed_ms);
        if (axis[a].qs_latched && st == CIA402_OPERATION_ENABLED)
            w.controlword = 0x0002;
        if (st != CIA402_OPERATION_ENABLED) {
            w.target = axis[a].actual;
            axis[a].previous_emitted = axis[a].actual;
            w.goal_ok = true;
            continue;
        }
        if (use_custom && axis[a].custom_law && !axis[a].qs_latched) {
            if (std::isfinite(custom_goal[a])) track_set_goal(axis[a].track, custom_goal[a]);
        }
        double cont = track_step(axis[a].track, axis[a].limits, dt_s);
        int32_t q = 0;
        if (!overflow_i32(cont, q)) {
            w.target = axis[a].previous_emitted;
            w.goal_ok = false;
        } else {
            w.target = q;
            axis[a].previous_emitted = q;
            w.goal_ok = true;
        }
    }
}

void cycle_observe_status(AxisRuntime axis[2], uint64_t now_ns, uint64_t confirm_timeout_ns, CycleStepResult& out)
{
    for (int a = 0; a < 2; ++a) {
        if (!axis[a].enabled || !axis[a].present) continue;
        Cia402State st = cia402_state_from_statusword(axis[a].statusword);
        if (axis[a].qs_latched) {
            if (st == CIA402_QUICK_STOP) axis[a].qs_sw_active_seen = true;
            if (st == CIA402_SWITCH_ON_DISABLED || st == CIA402_QUICK_STOP)
                axis[a].qs_complete_seen = (st == CIA402_SWITCH_ON_DISABLED) || axis[a].qs_complete_seen;
            if (st == CIA402_SWITCH_ON_DISABLED) axis[a].qs_complete_seen = true;
        }
        if (axis[a].pending_seq == 0) continue;
        bool done = false;
        bool ok = false;
        switch (axis[a].pending_type) {
        case CMD_ENABLE:
            ok = (st == CIA402_OPERATION_ENABLED);
            done = ok;
            break;
        case CMD_DISABLE:
            ok = (st == CIA402_SWITCH_ON_DISABLED || st == CIA402_READY || st == CIA402_NOT_READY);
            done = ok;
            break;
        case CMD_QUICKSTOP:
            ok = (st == CIA402_QUICK_STOP || st == CIA402_SWITCH_ON_DISABLED);
            done = ok;
            break;
        case CMD_CLEAR_QUICKSTOP:
            ok = !axis[a].qs_latched && st != CIA402_QUICK_STOP;
            done = ok;
            break;
        default:
            axis[a].pending_seq = 0;
            continue;
        }
        if (done && ok) {
            push_raw(out, axis[a].pending_seq, axis[a].pending_type, (uint8_t)(1u << a),
                     ACK_CONFIRMED, REJ_NONE);
            axis[a].pending_seq = 0;
        } else if (confirm_timeout_ns && axis[a].pending_since_ns
                   && now_ns >= axis[a].pending_since_ns + confirm_timeout_ns) {
            push_raw(out, axis[a].pending_seq, axis[a].pending_type, (uint8_t)(1u << a),
                     ACK_TIMEOUT, REJ_NONE);
            axis[a].pending_seq = 0;
        }
    }
}

void cycle_update_target_flags(AxisRuntime axis[2], int32_t tol_counts, int need_streak)
{
    if (need_streak < 1) need_streak = 1;
    if (tol_counts < 0) tol_counts = 0;
    for (int a = 0; a < 2; ++a) {
        if (!axis[a].move_outstanding) {
            axis[a].at_target_streak = 0;
            continue;
        }
        if (cia402_state_from_statusword(axis[a].statusword)==CIA402_OPERATION_ENABLED && axis_in_target_window(axis[a], tol_counts))
            axis[a].at_target_streak++;
        else
            axis[a].at_target_streak = 0;
    }
}

bool axis_target_reached(const AxisRuntime& a, int need_streak)
{
    return a.move_outstanding && a.at_target_streak >= (need_streak < 1 ? 1 : need_streak);
}
