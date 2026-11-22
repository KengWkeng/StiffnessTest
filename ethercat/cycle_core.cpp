#include "cycle_core.h"

#include <cmath>
#include <cstdint>

namespace {

bool overflow_i32(double v, int32_t& out)
{
    if (!std::isfinite(v)) return false;
    if (v > 2147483647.0 || v < -2147483648.0) return false;
    out = (int32_t)std::llround(v);
    return true;
}

void push_ack(CycleStepResult& out, uint32_t seq, CmdAck ack)
{
    if (out.nresults >= 8) return;
    out.results[out.nresults].seq = seq;
    out.results[out.nresults].ack = ack;
    out.nresults++;
}

bool axis_operation(const AxisRuntime& a)
{
    return cia402_state_from_statusword(a.statusword) == CIA402_OPERATION_ENABLED;
}

} // namespace

void cycle_apply_cmds(AxisRuntime axis[2], const MotionCmd* cmds, int ncmds,
                      uint32_t epoch, uint64_t now_ns, CustomLaw custom, CycleStepResult& out)
{
    for (int i = 0; i < ncmds; ++i) {
        const MotionCmd& c = cmds[i];
        if (c.epoch != epoch) {
            push_ack(out, c.seq, ACK_OLD_EPOCH);
            continue;
        }
        if (c.deadline_ns != 0 && now_ns > c.deadline_ns) {
            push_ack(out, c.seq, ACK_EXPIRED);
            continue;
        }
        if ((c.axis_mask & 0x3u) == 0x3u) {
            if (!axis[0].enabled || !axis[0].present || !axis[1].enabled || !axis[1].present) {
                push_ack(out, c.seq, ACK_REJECTED);
                continue;
            }
        }
        bool ok = true;
        if (c.type == CMD_SWITCH_LAW) {
            for (int a = 0; a < 2; ++a) {
                if ((c.axis_mask & (1u << a)) == 0) continue;
                if (!axis[a].enabled) { ok = false; continue; }
                if (axis_operation(axis[a])) { ok = false; continue; }
                axis[a].custom_law = c.law_id != 0 && custom.step != nullptr;
                if (custom.reset) {
                    int32_t act[2] = {axis[0].actual, axis[1].actual};
                    custom.reset(custom.ctx, act);
                }
            }
            push_ack(out, c.seq, ok ? ACK_APPLIED : ACK_REJECTED);
            continue;
        }
        int touched = 0;
        for (int a = 0; a < 2; ++a) {
            if ((c.axis_mask & (1u << a)) == 0) continue;
            ++touched;
            if (!axis[a].enabled || !axis[a].present) { ok = false; continue; }
            if (c.type == CMD_ENABLE) {
                if (!axis[a].mode_confirmed || !axis[a].dc_ready || !axis[a].allow_motion) { ok = false; continue; }
                axis[a].fsm.goal = CIA402_GOAL_OPERATION;
                /* 已经请求过运行使能时不再对齐，避免运动中的使能命令把目标打回实际位置。 */
                if (!axis[a].operation_requested) {
                    axis[a].operation_requested = true;
                    track_align(axis[a].track, axis[a].actual);
                    axis[a].desired_goal = axis[a].actual;
                    axis[a].previous_emitted = axis[a].actual;
                }
            } else if (c.type == CMD_DISABLE) {
                axis[a].operation_requested = false;
                axis[a].fsm.goal = CIA402_GOAL_DISABLE;
            } else if (c.type == CMD_ABSOLUTE || c.type == CMD_DELTA) {
                int32_t g = c.value[a];
                if (c.type == CMD_DELTA) {
                    int64_t sum = (int64_t)axis[a].desired_goal + (int64_t)c.value[a];
                    if (sum > 2147483647LL || sum < -2147483648LL) { ok = false; continue; }
                    g = (int32_t)sum;
                }
                axis[a].desired_goal = g;
                track_set_goal(axis[a].track, (double)g);
            } else {
                ok = false;
            }
        }
        if (touched == 0) ok = false;
        push_ack(out, c.seq, ok ? ACK_APPLIED : ACK_REJECTED);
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
        if (!axis[a].operation_requested) axis[a].fsm.goal = CIA402_GOAL_DISABLE;
        w.controlword = cia402_controlword(&axis[a].fsm, st, elapsed_ms);
        if (st != CIA402_OPERATION_ENABLED) {
            w.target = axis[a].actual;
            axis[a].previous_emitted = axis[a].actual;
            w.goal_ok = true;
            continue;
        }
        if (use_custom && axis[a].custom_law) {
            /* 自定义输出只作为目标，默认解析规划不再改 goal。限幅仍执行。 */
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
