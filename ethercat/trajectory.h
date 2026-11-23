#ifndef STIFFNESS_TRAJECTORY_H
#define STIFFNESS_TRAJECTORY_H

/* 参考提交只有匀速 csp_approach。梯形和 S 形是这里新增的。
   none：不建时间轨迹，直接接纳目标，出口仍用速度/加速度限幅，阶跃会被拉开。
   trapezoidal：从静止按 maxSpeed/maxAccel 生成梯形（短行程为三角）。
   s_curve：加速度按 maxJerk 连续变化。jerk 只在此模式使用。 */

enum TrajectoryMode {
    TRAJ_NONE = 0,
    TRAJ_TRAPEZOID = 1,
    TRAJ_S_CURVE = 2
};

struct AxisTrack {
    double pos = 0;
    double vel = 0;
    double acc = 0;
    double goal = 0;
    bool aligned = false;
    bool analytic = false;
    double origin = 0;
    double vpeak = 0;
    double t_acc = 0;
    double t_cruise = 0;
    double t = 0;
    int dir = 1;
};

struct TrackLimits {
    double max_speed = 0;
    double max_accel = 0;
    double max_jerk = 0;
    TrajectoryMode mode = TRAJ_NONE;
};

double track_step(AxisTrack& axis, const TrackLimits& lim, double dt);
void track_align(AxisTrack& axis, double actual_counts);
void track_set_goal(AxisTrack& axis, double goal_counts);

#endif
