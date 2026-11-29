#include "cycle_core.h"
#include "axis_units.h"

#include <cmath>
#include <cstdint>
#include <cstring>

namespace {

int32_t iabs32(int32_t v)
{
    if (v >= 0) return v;
    if (v == static_cast<int32_t>(0x80000000u)) return 0x7fffffff;
    return -v;
}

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

int mask_bits(uint8_t m)
{
    return ((m & 1u) ? 1 : 0) + ((m & 2u) ? 1 : 0);
}

uint8_t enabled_present_mask(const AxisRuntime axis[2])
{
    uint8_t m = 0;
    for (int a = 0; a < 2; ++a)
        if (axis[a].enabled && axis[a].present) m = (uint8_t)(m | (1u << a));
    return m;
}

/* 命令覆盖全部当前启用轴，或掩码含多于 1 轴：走虚拟主轴。单轴微调走本轴轨迹。 */
bool use_virtual_master(uint8_t cmd_mask, uint8_t enabled_mask)
{
    uint8_t m = (uint8_t)(cmd_mask & enabled_mask & 0x3u);
    if (m == 0) return false;
    if (mask_bits(m) > 1) return true;
    return m == (uint8_t)(enabled_mask & 0x3u);
}

int first_bit(uint8_t m)
{
    if (m & 1u) return 0;
    if (m & 2u) return 1;
    return 0;
}

bool map_s(const AxisRuntime& a, int32_t s, int32_t& out)
{
    bool ok = false;
    out = map_s_to_target(a.zero, a.direction, s, ok);
    return ok;
}

int32_t rel_s(const AxisRuntime& a, int32_t counts, bool& ok)
{
    return rel_s_from_actual(counts, a.zero, a.direction, ok);
}

void latch_pending(AxisRuntime& a, const MotionCmd& c, uint64_t now_ns)
{
    a.pending_seq = c.seq;
    a.pending_type = c.type;
    a.pending_since_ns = now_ns;
}

void ensure_master_limits(VirtualMaster& vm, const AxisRuntime axis[2])
{
    if (vm.limits.max_speed > 0 && vm.limits.max_accel > 0) return;
    for (int a = 0; a < 2; ++a) {
        if (!axis[a].enabled) continue;
        if (!(vm.limits.max_speed > 0)) vm.limits.max_speed = axis[a].limits.max_speed;
        if (!(vm.limits.max_accel > 0)) vm.limits.max_accel = axis[a].limits.max_accel;
        if (!(vm.limits.max_jerk > 0)) vm.limits.max_jerk = axis[a].limits.max_jerk;
        if (vm.limits.mode == TRAJ_NONE) vm.limits.mode = axis[a].limits.mode;
        break;
    }
}

void align_master_to_rel(VirtualMaster& vm, double s0)
{
    track_align(vm.track, s0);
    int32_t q = 0;
    if (overflow_i32(s0, q)) vm.s_cmd = q;
    else vm.s_cmd = 0;
    if (!vm.move_outstanding) vm.s_goal = vm.s_cmd;
    vm.aligned = true;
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
    case CMD_SET_ZERO: return "SET_ZERO";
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
                      uint32_t epoch, uint64_t now_ns, CustomLaw custom, CycleStepResult& out,
                      VirtualMaster* master)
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

        const bool strict_mask = (c.type == CMD_ABSOLUTE || c.type == CMD_DELTA
                                  || c.type == CMD_ENABLE || c.type == CMD_SET_ZERO);
        uint8_t orig = (uint8_t)(c.axis_mask & 0x3u);
        uint8_t eff_mask = orig;
        uint8_t reason_pre = REJ_NONE;
        bool pre_ok = true;
        if (strict_mask) {
            for (int a = 0; a < 2; ++a) {
                if ((orig & (1u << a)) == 0) continue;
                if (!axis[a].enabled) { pre_ok = false; reason_pre = REJ_AXIS_DISABLED; }
                else if (!axis[a].present) { pre_ok = false; if (reason_pre == REJ_NONE) reason_pre = REJ_NOT_PRESENT; }
            }
            if (!pre_ok) {
                push_ack(out, c, ACK_REJECTED, reason_pre);
                continue;
            }
        } else {
            for (int a = 0; a < 2; ++a) {
                if ((eff_mask & (1u << a)) && (!axis[a].enabled || !axis[a].present))
                    eff_mask = (uint8_t)(eff_mask & ~(1u << a));
            }
            if (eff_mask == 0) {
                push_ack(out, c, ACK_REJECTED, REJ_MASK);
                continue;
            }
        }

        MotionCmd cmd = c;
        cmd.axis_mask = eff_mask;

        if (c.type == CMD_SWITCH_LAW) {
            bool ok = true;
            uint8_t reason = REJ_NONE;
            for (int a = 0; a < 2; ++a) {
                if ((cmd.axis_mask & (1u << a)) == 0) continue;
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

        /* 先对全部目标轴做检查，通过后再统一写入，避免一轴成功一轴拒绝。 */
        bool ok = true;
        uint8_t reason = REJ_NONE;
        int touched = 0;
        for (int a = 0; a < 2; ++a) {
            if ((cmd.axis_mask & (1u << a)) == 0) continue;
            ++touched;
            if (!axis[a].enabled) { ok = false; reason = REJ_AXIS_DISABLED; continue; }
            if (!axis[a].present) { ok = false; reason = REJ_NOT_PRESENT; continue; }
            if (c.type == CMD_ENABLE) {
                if (axis[a].qs_latched) { ok = false; reason = REJ_QS_LATCHED; }
                else if (axis_fault(axis[a])) { ok = false; reason = REJ_FAULT; }
                else if (!axis[a].mode_confirmed) { ok = false; reason = REJ_MODE; }
                else if (!axis[a].dc_ready) { ok = false; reason = REJ_DC; }
                else if (!axis[a].allow_motion) { ok = false; reason = REJ_ALLOW_MOTION; }
            } else if (c.type == CMD_ABSOLUTE || c.type == CMD_DELTA) {
                if (axis[a].qs_latched) { ok = false; reason = REJ_QS_LATCHED; }
                else if (!axis[a].operation_requested) { ok = false; reason = REJ_NOT_ENABLED; }
            } else if (c.type == CMD_SET_ZERO) {
                /* 允许未使能时锁存当前编码器作为零点。 */
            } else if (c.type == CMD_DISABLE || c.type == CMD_QUICKSTOP || c.type == CMD_CLEAR_QUICKSTOP) {
            } else {
                ok = false;
                reason = REJ_BAD_TYPE;
            }
        }
        if (touched == 0) { ok = false; if (reason == REJ_NONE) reason = REJ_MASK; }

        /* 运动目标：先算出相对 s 并检查映射溢出，失败则整条命令不落地。 */
        bool master_move = false;
        int32_t s_target = 0;
        int32_t abs_goal[2] = {0, 0};
        if (ok && (c.type == CMD_ABSOLUTE || c.type == CMD_DELTA)) {
            uint8_t en_mask = enabled_present_mask(axis);
            master_move = (master != nullptr) && use_virtual_master(cmd.axis_mask, en_mask);
            int fb = first_bit(cmd.axis_mask);
            if (master_move) {
                if (c.type == CMD_ABSOLUTE) {
                    s_target = (cmd.axis_mask & 1u) ? c.value[0] : c.value[fb];
                    if (c.value[fb] != 0 && c.value[0] == 0 && fb != 0) s_target = c.value[fb];
                } else {
                    int64_t sum = (int64_t)master->s_cmd + (int64_t)c.value[fb];
                    if (c.value[0] != 0 && fb != 0) sum = (int64_t)master->s_cmd + (int64_t)c.value[0];
                    if (sum > 2147483647LL || sum < -2147483648LL) { ok = false; reason = REJ_OVERFLOW; }
                    else s_target = (int32_t)sum;
                }
                if (ok) {
                    for (int a = 0; a < 2; ++a) {
                        if ((cmd.axis_mask & (1u << a)) == 0) continue;
                        if (!map_s(axis[a], s_target, abs_goal[a])) { ok = false; reason = REJ_OVERFLOW; break; }
                    }
                }
            } else {
                for (int a = 0; a < 2; ++a) {
                    if ((cmd.axis_mask & (1u << a)) == 0) continue;
                    int32_t s = c.value[a];
                    if (c.type == CMD_DELTA) {
                        bool rok = true;
                        int32_t cur = rel_s(axis[a], axis[a].desired_goal, rok);
                        if (!rok) { ok = false; reason = REJ_OVERFLOW; break; }
                        int64_t sum = (int64_t)cur + (int64_t)s;
                        if (sum > 2147483647LL || sum < -2147483648LL) { ok = false; reason = REJ_OVERFLOW; break; }
                        s = (int32_t)sum;
                    }
                    if (!map_s(axis[a], s, abs_goal[a])) { ok = false; reason = REJ_OVERFLOW; break; }
                    /* 暂存在 value 风格：用 abs_goal */
                }
            }
        }

        if (!ok) {
            push_ack(out, c, ACK_REJECTED, reason);
            continue;
        }

        for (int a = 0; a < 2; ++a) {
            if ((cmd.axis_mask & (1u << a)) == 0) continue;
            if (c.type == CMD_ENABLE) {
                axis[a].fsm.goal = CIA402_GOAL_OPERATION;
                if (!axis[a].operation_requested) {
                    axis[a].operation_requested = true;
                    track_align(axis[a].track, axis[a].actual);
                    axis[a].desired_goal = axis[a].actual;
                    axis[a].previous_emitted = axis[a].actual;
                    axis[a].follow_master = false;
                    axis[a].frozen_target = axis[a].actual;
                    axis[a].target_frozen = true;
                    axis[a].enable_dwell_ms = 0;
                    axis[a].enable_dwell_ready = false;
                    axis[a].enable_of_ms = 0;
                    axis[a].enable_persist_ms = 0;
                    axis[a].enable_dwell_min = axis[a].actual;
                    axis[a].enable_dwell_max = axis[a].actual;
                }
                latch_pending(axis[a], cmd, now_ns);
            } else if (c.type == CMD_DISABLE) {
                axis[a].operation_requested = false;
                axis[a].move_outstanding = false;
                axis[a].follow_master = false;
                axis[a].target_frozen = false;
                if (axis[a].qs_latched)
                    axis[a].fsm.goal = CIA402_GOAL_QUICK_STOP;
                else
                    axis[a].fsm.goal = CIA402_GOAL_DISABLE;
                latch_pending(axis[a], cmd, now_ns);
            } else if (c.type == CMD_QUICKSTOP) {
                axis[a].qs_latched = true;
                axis[a].qs_sdo_want = true;
                axis[a].qs_hold_cw = 0x0002;
                axis[a].operation_requested = false;
                axis[a].move_outstanding = false;
                axis[a].follow_master = false;
                axis[a].target_frozen = false;
                axis[a].fsm.goal = CIA402_GOAL_QUICK_STOP;
                latch_pending(axis[a], cmd, now_ns);
            } else if (c.type == CMD_CLEAR_QUICKSTOP) {
                axis[a].qs_latched = false;
                axis[a].qs_sdo_want = false;
                axis[a].qs_sdo_sent = false;
                axis[a].qs_sdo_ok = false;
                axis[a].qs_sw_active_seen = false;
                axis[a].qs_complete_seen = false;
                axis[a].operation_requested = false;
                axis[a].move_outstanding = false;
                axis[a].follow_master = false;
                axis[a].target_frozen = false;
                axis[a].fsm.goal = CIA402_GOAL_DISABLE;
                track_align(axis[a].track, axis[a].actual);
                axis[a].desired_goal = axis[a].actual;
                axis[a].previous_emitted = axis[a].actual;
                latch_pending(axis[a], cmd, now_ns);
            } else if (c.type == CMD_SET_ZERO) {
                axis[a].zero = axis[a].actual;
                axis[a].have_zero = true;
                axis[a].zero_seq++;
                axis[a].desired_goal = axis[a].actual;
                axis[a].previous_emitted = axis[a].actual;
                axis[a].move_outstanding = false;
                axis[a].follow_master = false;
                axis[a].at_target_streak = 0;
                track_align(axis[a].track, axis[a].actual);
                latch_pending(axis[a], cmd, now_ns);
            } else if (c.type == CMD_ABSOLUTE || c.type == CMD_DELTA) {
                axis[a].target_frozen = false;
                axis[a].desired_goal = abs_goal[a];
                axis[a].move_outstanding = true;
                axis[a].at_target_streak = 0;
                axis[a].move_seq++;
                if (master_move) {
                    axis[a].follow_master = true;
                } else {
                    axis[a].follow_master = false;
                    track_align(axis[a].track, (double)axis[a].previous_emitted);
                    track_set_goal(axis[a].track, (double)abs_goal[a]);
                }
                latch_pending(axis[a], cmd, now_ns);
            }
        }

        if (c.type == CMD_SET_ZERO && master
            && cmd.axis_mask == enabled_present_mask(axis)) {
            align_master_to_rel(*master, 0);
            master->s_cmd = 0;
            master->s_goal = 0;
            master->move_outstanding = false;
            master->move_mask = 0;
        }
        if ((c.type == CMD_ABSOLUTE || c.type == CMD_DELTA) && master_move && master) {
            ensure_master_limits(*master, axis);
            if (!master->aligned) {
                /* 尚未在使能边沿对齐时，从当前理想指令（默认 0）起步，不改用实际位置以免引入跟随误差。 */
                align_master_to_rel(*master, (double)master->s_cmd);
            }
            master->s_goal = s_target;
            master->move_outstanding = true;
            master->move_mask = cmd.axis_mask;
            track_set_goal(master->track, (double)s_target);
        }
        if (c.type == CMD_QUICKSTOP && master) {
            master->move_outstanding = false;
            master->aligned = false;
        }
        if (c.type == CMD_DISABLE && master) {
            bool any_req = false;
            for (int a = 0; a < 2; ++a)
                if (axis[a].enabled && axis[a].operation_requested) any_req = true;
            if (!any_req) {
                master->move_outstanding = false;
                master->aligned = false;
            }
        }
        push_ack(out, c, ACK_APPLIED, REJ_NONE);
    }
}

void cycle_emit(AxisRuntime axis[2], double dt_s, uint32_t elapsed_ms, CustomLaw custom, CycleStepResult& out,
                VirtualMaster* master)
{
    /* 双轴联动：任一轴故障，或使能过程中意外掉出 Operation Enabled，同周期快停全部已启用轴。 */
    if (mask_bits(enabled_present_mask(axis)) >= 2) {
        bool trip = false;
        for (int a = 0; a < 2; ++a) {
            if (!axis[a].enabled || !axis[a].present) continue;
            if (axis_fault(axis[a])) trip = true;
            if (axis[a].was_op && !axis_operation(axis[a]) && axis[a].operation_requested && !axis[a].qs_latched)
                trip = true;
        }
        if (trip) {
            for (int a = 0; a < 2; ++a) {
                if (!axis[a].enabled || !axis[a].present) continue;
                axis[a].qs_latched = true;
                axis[a].qs_sdo_want = true;
                axis[a].qs_hold_cw = 0x0002;
                axis[a].operation_requested = false;
                axis[a].move_outstanding = false;
                axis[a].follow_master = false;
                axis[a].fsm.goal = CIA402_GOAL_QUICK_STOP;
            }
            if (master) {
                master->move_outstanding = false;
                master->aligned = false;
            }
        }
    }

    if (master) {
        /* 刚进入使能：把主轨迹起点对齐到当前相对位置，避免首次切入阶跃。已使能的连续运动不对齐实际位置。 */
        int n = 0;
        double sum = 0;
        bool any_new = false;
        bool any_op = false;
        for (int a = 0; a < 2; ++a) {
            if (!axis[a].enabled || !axis[a].present) continue;
            bool op = axis_operation(axis[a]);
            if (op) {
                any_op = true;
                bool ok = true;
                int32_t r = rel_s(axis[a], axis[a].actual, ok);
                if (ok) { sum += (double)r; ++n; }
                if (!axis[a].was_op && axis[a].operation_requested) any_new = true;
            }
        }
        if (!any_op) {
            master->aligned = false;
        } else if (any_new && n > 0 && !master->move_outstanding) {
            align_master_to_rel(*master, sum / (double)n);
        }
    }

    double custom_goal[2] = {0, 0};
    bool use_custom = false;
    if (custom.step && (axis[0].custom_law || axis[1].custom_law)) {
        int32_t act[2] = {axis[0].actual, axis[1].actual};
        custom_goal[0] = axis[0].desired_goal;
        custom_goal[1] = axis[1].desired_goal;
        custom.step(custom.ctx, act, custom_goal);
        use_custom = true;
    }

    bool step_master = false;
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
            axis[a].target_frozen = false;
            axis[a].enable_dwell_ready = false;
            axis[a].enable_dwell_ms = 0;
            axis[a].enable_of_ms = 0;
            axis[a].enable_persist_ms = 0;
        }
        w.controlword = cia402_controlword(&axis[a].fsm, st, elapsed_ms);
        if (axis[a].qs_latched && st == CIA402_OPERATION_ENABLED)
            w.controlword = 0x0002;

        const uint32_t dt_ms = elapsed_ms ? elapsed_ms : 1u;
        if (axis[a].operation_requested && !axis[a].qs_latched && axis[a].target_frozen
            && st == CIA402_SWITCHED_ON && !axis[a].enable_dwell_ready) {
            if (axis[a].enable_dwell_ms == 0) {
                axis[a].enable_dwell_min = axis[a].actual;
                axis[a].enable_dwell_max = axis[a].actual;
            }
            if (axis[a].actual < axis[a].enable_dwell_min) axis[a].enable_dwell_min = axis[a].actual;
            if (axis[a].actual > axis[a].enable_dwell_max) axis[a].enable_dwell_max = axis[a].actual;
            axis[a].enable_dwell_ms += dt_ms;
            const int32_t dev = iabs32(axis[a].actual - axis[a].frozen_target);
            const int32_t pp = axis[a].enable_dwell_max - axis[a].enable_dwell_min;
            if (dev > 50000) {
                axis[a].operation_requested = false;
                axis[a].fsm.goal = CIA402_GOAL_DISABLE;
                axis[a].target_frozen = false;
                w.controlword = cia402_controlword(&axis[a].fsm, st, elapsed_ms);
            } else if (axis[a].enable_dwell_ms >= 800u
                       || (axis[a].enable_dwell_ms >= 100u && dev <= 80 && pp <= 80)) {
                axis[a].enable_dwell_ready = true;
            } else {
                w.controlword = 0x0007;
            }
        }

        const bool motion_cmd = axis[a].follow_master
            || axis[a].move_outstanding
            || (use_custom && axis[a].custom_law);
        if (motion_cmd && axis[a].target_frozen)
            axis[a].target_frozen = false;
        const bool hold_frozen = axis[a].target_frozen && !axis[a].qs_latched && !motion_cmd;

        if (st != CIA402_OPERATION_ENABLED) {
            w.target = hold_frozen ? axis[a].frozen_target : axis[a].actual;
            axis[a].previous_emitted = w.target;
            w.goal_ok = true;
            continue;
        }

        /* 无运动命令时保持 607A 冻结。合环约 300 计数的短时扰动会自己拉回，不因单周期偏差掉使能。 */
        if (hold_frozen) {
            w.target = axis[a].frozen_target;
            axis[a].previous_emitted = axis[a].frozen_target;
            w.goal_ok = true;
            axis[a].enable_of_ms += dt_ms;
            const int32_t dev = iabs32(axis[a].actual - axis[a].frozen_target);
            if (dev > 50000) {
                axis[a].operation_requested = false;
                axis[a].fsm.goal = CIA402_GOAL_DISABLE;
                axis[a].target_frozen = false;
                w.controlword = cia402_controlword(&axis[a].fsm, st, elapsed_ms);
            } else if (axis[a].enable_of_ms > 500u && dev > 2000) {
                axis[a].enable_persist_ms += dt_ms;
                if (axis[a].enable_persist_ms >= 500u) {
                    axis[a].operation_requested = false;
                    axis[a].fsm.goal = CIA402_GOAL_DISABLE;
                    axis[a].target_frozen = false;
                    w.controlword = cia402_controlword(&axis[a].fsm, st, elapsed_ms);
                }
            } else {
                axis[a].enable_persist_ms = 0;
            }
            continue;
        }

        if (use_custom && axis[a].custom_law && !axis[a].qs_latched) {
            if (std::isfinite(custom_goal[a])) track_set_goal(axis[a].track, custom_goal[a]);
            axis[a].follow_master = false;
        }
        if (axis[a].follow_master && master && !axis[a].qs_latched && !axis[a].custom_law) {
            step_master = true;
            continue;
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

    if (step_master && master) {
        ensure_master_limits(*master, axis);
        if (!master->aligned)
            align_master_to_rel(*master, (double)master->s_cmd);
        double s = track_step(master->track, master->limits, dt_s);
        int32_t s_i = master->s_cmd;
        bool sok = overflow_i32(s, s_i);
        if (sok) master->s_cmd = s_i;
        for (int a = 0; a < 2; ++a) {
            if (!axis[a].follow_master || !axis[a].enabled || !axis[a].present) continue;
            if (cia402_state_from_statusword(axis[a].statusword) != CIA402_OPERATION_ENABLED) continue;
            PdoWrite& w = out.axis[a];
            int32_t t = 0;
            if (!sok || !map_s(axis[a], master->s_cmd, t)) {
                w.target = axis[a].previous_emitted;
                w.goal_ok = false;
            } else {
                w.target = t;
                axis[a].previous_emitted = t;
                w.goal_ok = true;
            }
        }
    }

    for (int a = 0; a < 2; ++a)
        axis[a].was_op = axis_operation(axis[a]);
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
        const bool enabled = cia402_state_from_statusword(axis[a].statusword) == CIA402_OPERATION_ENABLED;
        const bool in_win = enabled && axis_in_target_window(axis[a], tol_counts);
        if (in_win) {
            if (axis[a].at_target_streak < need_streak)
                axis[a].at_target_streak++;
        } else if (axis[a].at_target_streak >= need_streak && enabled) {
            /* 已确认到位后忽略位置抖动，掉使能仍取消到位。 */
        } else {
            axis[a].at_target_streak = 0;
        }
    }
}

bool axis_target_reached(const AxisRuntime& a, int need_streak)
{
    return a.move_outstanding && a.at_target_streak >= (need_streak < 1 ? 1 : need_streak);
}
