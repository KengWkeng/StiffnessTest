#ifndef STIFFNESS_LINEAR_RUNTIME_LOAD_H
#define STIFFNESS_LINEAR_RUNTIME_LOAD_H

#include "app_config.h"
#include "axis_units.h"
#include "cia402.h"
#include "cycle_core.h"
#include "bus_snapshot.h"
#include "pdo_profile.h"

#include <algorithm>

inline void linear_load_from_config(LinearRuntime& L, const LinearAxisJson& ax,
                                    bool present, bool realtime_ok)
{
    linear_init(L);
    L.enabled = ax.enabled;
    L.present = present && ax.enabled;
    /* PP/PV 默认 FreeRun，不要求 SYNC0。若配置了非 0 的 assignActivate，连接时会写入 DC，此处同样视为已就绪。 */
    L.dc_ready = true;
    L.peak_current_ok = ax.peak_current_01a
        && *ax.peak_current_01a >= 1
        && *ax.peak_current_01a <= CL3B_EC503_PEAK_CURRENT_MAX_01A;
    L.peak_current_01a = ax.peak_current_01a.value_or(0);
    L.allow_motion = ax.allow_motion && L.present && realtime_ok;
    L.direction = ax.direction;
    L.statusword = 0x0250;
    L.desired_mode = LINEAR_MODE_PP;
    L.actual_mode = 0;
    L.mode_confirmed = false;
    AxisJson as = linear_as_axis(ax);
    const double fac = axis_effective_factor(as);
    const InputScaleOp op = axis_effective_op(as);
    int32_t v = 0;
    if (ax.soft_limit_forward && user_to_rel_counts(op, fac, *ax.soft_limit_forward, v))
        L.soft_fwd = v;
    if (ax.soft_limit_reverse && user_to_rel_counts(op, fac, *ax.soft_limit_reverse, v))
        L.soft_rev = v;
    if (ax.max_speed && user_to_rel_counts(op, fac, *ax.max_speed, v) && v > 0)
        L.max_speed = v;
    if (ax.max_accel && user_to_rel_counts(op, fac, *ax.max_accel, v) && v > 0)
        L.profile_acc = v;
    if (ax.max_decel && user_to_rel_counts(op, fac, *ax.max_decel, v) && v > 0)
        L.profile_dec = v;
    else
        L.profile_dec = L.profile_acc;
    if (ax.jog_speed && user_to_rel_counts(op, fac, *ax.jog_speed, v) && v > 0)
        L.jog_speed = v;
    if (L.jog_speed > L.max_speed)
        L.jog_speed = L.max_speed;
    L.profile_vel = L.max_speed;
    if (ax.zero_counts) {
        L.zero = *ax.zero_counts;
        L.have_zero = true;
    }
}

inline void linear_fill_snap(BusSnapshot& snap, const LinearRuntime& L, const LinearPdoWrite* w)
{
    snap.linear.configured = L.enabled;
    snap.linear.present = L.present;
    snap.linear.allow_motion = L.allow_motion;
    snap.linear.have_zero = L.have_zero;
    snap.linear.actual = L.actual;
    snap.linear.target = L.target_pos;
    snap.linear.zero = L.zero;
    snap.linear.jog_vel = L.jog_vel;
    snap.linear.statusword = L.statusword;
    snap.linear.error_code = L.error_code;
    snap.linear.mode = L.actual_mode;
    snap.linear.mode_ok = L.mode_confirmed;
    snap.linear.move_seq = L.move_seq;
    snap.linear.zero_seq = L.zero_seq;
    auto view = cia402_decode_statusword(L.statusword);
    snap.linear.cia_state = (uint8_t)view.state;
    snap.linear.operation_enabled = view.operation_enabled;
    snap.linear.switched_on = view.switched_on || view.operation_enabled;
    snap.linear.qs_latched = L.qs_latched;
    snap.linear.qs_active = view.quick_stop_active;
    snap.linear.fault = view.fault || view.fault_reaction;
    snap.linear.at_target = linear_target_reached(L, 5) || (view.operation_enabled && L.desired_mode == LINEAR_MODE_PP && linear_in_target_window(L, 5) && L.jog_vel == 0);
    snap.linear.running = view.operation_enabled && (L.jog_vel != 0 || (L.move_outstanding && !snap.linear.at_target));
    if (w && w->live)
        snap.linear.controlword = w->controlword;
}

#endif
