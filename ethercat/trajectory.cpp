#include "trajectory.h"

#include <algorithm>
#include <cmath>

namespace {

double clamp_mag(double v, double lim)
{
    if (lim < 0) lim = 0;
    if (v > lim) return lim;
    if (v < -lim) return -lim;
    return v;
}

void build_trap(AxisTrack& axis, double vmax, double amax)
{
    double delta = axis.goal - axis.pos;
    double dist = std::abs(delta);
    axis.dir = delta >= 0 ? 1 : -1;
    axis.origin = axis.pos;
    axis.t = 0;
    if (!(vmax > 0) || !(amax > 0) || dist < 1e-9) {
        axis.analytic = false;
        axis.vpeak = 0;
        axis.t_acc = 0;
        axis.t_cruise = 0;
        return;
    }
    double d_acc = (vmax * vmax) / (2.0 * amax);
    if (dist <= 2.0 * d_acc) {
        axis.vpeak = std::sqrt(dist * amax);
        axis.t_acc = axis.vpeak / amax;
        axis.t_cruise = 0;
    } else {
        axis.vpeak = vmax;
        axis.t_acc = vmax / amax;
        axis.t_cruise = (dist - 2.0 * d_acc) / vmax;
    }
    axis.analytic = true;
}

double sample_trap(AxisTrack& axis, double amax, double dt)
{
    axis.t += dt;
    double ta = axis.t_acc;
    double tc = axis.t_cruise;
    double total = 2.0 * ta + tc;
    double dist_total = (axis.goal - axis.origin) * axis.dir;
    double s = 0;
    double v = 0;
    if (axis.t >= total) {
        axis.pos = axis.goal;
        axis.vel = 0;
        axis.acc = 0;
        axis.analytic = false;
        return axis.pos;
    }
    if (axis.t < ta) {
        s = 0.5 * amax * axis.t * axis.t;
        v = amax * axis.t;
        axis.acc = amax * axis.dir;
    } else if (axis.t < ta + tc) {
        double u = axis.t - ta;
        s = 0.5 * amax * ta * ta + axis.vpeak * u;
        v = axis.vpeak;
        axis.acc = 0;
    } else {
        double u = axis.t - ta - tc;
        s = 0.5 * amax * ta * ta + axis.vpeak * tc + axis.vpeak * u - 0.5 * amax * u * u;
        v = axis.vpeak - amax * u;
        axis.acc = -amax * axis.dir;
    }
    if (s > dist_total) s = dist_total;
    axis.pos = axis.origin + axis.dir * s;
    axis.vel = axis.dir * v;
    return axis.pos;
}

double online_limit(AxisTrack& axis, const TrackLimits& lim, double dt)
{
    double vmax = std::max(0.0, lim.max_speed);
    double amax = std::max(0.0, lim.max_accel);
    bool jerk = lim.mode == TRAJ_S_CURVE && std::isfinite(lim.max_jerk) && lim.max_jerk > 0;
    double jmax = jerk ? lim.max_jerk : 0;
    if (!(amax > 0)) {
        axis.vel = 0;
        axis.acc = 0;
        return axis.pos;
    }
    double err = axis.goal - axis.pos;
    double stop = (axis.vel * axis.vel) / (2.0 * amax);
    if (jerk) {
        double t_kill = std::abs(axis.acc) / jmax;
        double v_after = axis.vel + 0.5 * axis.acc * t_kill;
        stop = std::abs(axis.vel) * t_kill + (v_after * v_after) / (2.0 * amax);
    }
    bool brake = (axis.vel * err < 0) || (std::abs(axis.vel) > 1e-9 && std::abs(err) <= stop);
    double a_des = 0;
    if (std::abs(err) < 0.5 && std::abs(axis.vel) <= amax * dt) {
        axis.pos = axis.goal;
        axis.vel = 0;
        axis.acc = 0;
        return axis.pos;
    }
    if (brake) a_des = -std::copysign(amax, std::abs(axis.vel) > 1e-12 ? axis.vel : err);
    else a_des = std::copysign(amax, err);
    if (axis.vel >= vmax && a_des > 0) a_des = 0;
    if (axis.vel <= -vmax && a_des < 0) a_des = 0;

    if (jerk) {
        double da = clamp_mag(a_des - axis.acc, jmax * dt);
        axis.acc += da;
        axis.acc = clamp_mag(axis.acc, amax);
    } else {
        axis.acc = a_des;
    }
    axis.vel = clamp_mag(axis.vel + axis.acc * dt, vmax);
    double next = axis.pos + axis.vel * dt;
    if ((axis.goal - axis.pos) * (axis.goal - next) <= 0 && std::abs(axis.vel) <= amax * dt + 1e-6) {
        axis.pos = axis.goal;
        axis.vel = 0;
        axis.acc = 0;
        return axis.pos;
    }
    axis.pos = next;
    return axis.pos;
}

} // namespace

void track_align(AxisTrack& axis, double actual_counts)
{
    axis.pos = actual_counts;
    axis.vel = 0;
    axis.acc = 0;
    axis.goal = actual_counts;
    axis.aligned = true;
    axis.analytic = false;
    axis.t = 0;
}

void track_set_goal(AxisTrack& axis, double goal_counts)
{
    axis.goal = goal_counts;
    axis.analytic = false;
}

double track_step(AxisTrack& axis, const TrackLimits& lim, double dt)
{
    if (!(dt > 0) || !std::isfinite(dt)) return axis.pos;
    if (lim.mode == TRAJ_TRAPEZOID) {
        if (!axis.analytic && std::abs(axis.vel) < 1e-6) build_trap(axis, lim.max_speed, lim.max_accel);
        if (axis.analytic) return sample_trap(axis, lim.max_accel, dt);
    } else {
        axis.analytic = false;
    }
    return online_limit(axis, lim, dt);
}
