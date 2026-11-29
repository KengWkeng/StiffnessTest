#ifndef STIFFNESS_APP_CONFIG_H
#define STIFFNESS_APP_CONFIG_H

#include "trajectory.h"
#include "axis_units.h"

#include <QString>
#include <QVector>
#include <cstdint>
#include <optional>
#include <cmath>

struct DcConfig {
    uint16_t assign_activate = 0;
    uint32_t sync0_cycle_ns = 0;
    int32_t sync0_shift_ns = 0;
};

struct AxisJson {
    bool enabled = false;
    std::optional<uint16_t> alias;
    /* alias==0 时为绝对环位置；非零别名时为相对位置，默认 0。 */
    std::optional<uint16_t> position;
    std::optional<uint32_t> vendor;
    std::optional<uint32_t> product;
    std::optional<uint32_t> revision;
    QString unit;
    std::optional<double> counts_per_unit; /* 兼容旧字段：视为 multiply 的倍率 */
    std::optional<double> input_scale_factor;
    InputScaleOp input_scale_op = InputScaleOp::Multiply;
    std::optional<double> soft_limit_forward;
    std::optional<double> soft_limit_reverse;
    std::optional<int32_t> zero_counts;
    int direction = 1;
    TrajectoryMode trajectory = TRAJ_NONE;
    std::optional<double> max_speed;
    std::optional<double> max_accel;
    std::optional<double> max_jerk;
    std::optional<DcConfig> dc;
    /* 默认 false：连接与读数不等于允许 CiA402 运行使能。 */
    bool allow_motion = false;
};

struct ForceChannelJson {
    double scale = 1;
    double a = 0, b = 0, c = 1, d = 0;
};

struct IoJson {
    bool enabled = false;
    std::optional<uint16_t> alias;
    /* alias==0 时必须给出绝对环位置，禁止默认成 0。 */
    std::optional<uint16_t> position;
    std::optional<uint32_t> vendor;
    std::optional<uint32_t> product;
    std::optional<uint32_t> revision;
    std::optional<uint32_t> module_ident;
    int slot = 0;
    ForceChannelJson ch[2];
};

struct DispSensorJson {
    bool enabled = false;
    std::optional<int> station;
    QString name;
};

struct DispBusJson {
    bool enabled = false;
    QString port;
    int baud = 38400;
    int data_bits = 8;
    QString parity = "none";
    int stop_bits = 1;
    int frame_gap_ms = 30;
    int response_timeout_ms = 200;
    int retries = 1;
    QVector<DispSensorJson> sensors;
};

struct RealtimeJson {
    int fifo_priority = 80;
    std::optional<int> cpu_affinity;
    bool mlock = true;
    QString if_permission_denied = "diagnostic-exchange-only";
};

/* 自动实验参数：位置类字段的单位与轴 unit 相同，已是导程倍率换算后的实际位置。 */
struct AutoTestJson {
    double end_position = 5.0;
    double step_interval = 1.0;
    int rounds = 3;
    int dwell_time_ms = 2000;
};

/* 解耦直线步进（CL3B-EC503）。禁止放入 axes[]。followMaster 必须为 false。
   peakCurrentA / peakCurrent01A 写入对象 0x2000（手册：峰值电流，单位 0.1 A）。
   速度/加速度/JOG 速度的单位与 unit 相同；当 unit=counts 且 inputScaleFactor=1 时即为脉冲、P/s、P/s²。 */
struct LinearAxisJson {
    bool enabled = false;
    QString display_name = QString::fromUtf8("直线步进");
    std::optional<uint16_t> alias;
    std::optional<uint16_t> position;
    std::optional<uint32_t> vendor;
    std::optional<uint32_t> product;
    std::optional<uint32_t> revision;
    QString unit;
    std::optional<double> input_scale_factor;
    InputScaleOp input_scale_op = InputScaleOp::Multiply;
    std::optional<double> soft_limit_forward;
    std::optional<double> soft_limit_reverse;
    std::optional<int32_t> zero_counts;
    int direction = 1;
    std::optional<double> max_speed;
    std::optional<double> max_accel;
    std::optional<double> max_decel;
    std::optional<double> jog_speed;
    uint32_t pulses_per_rev = 10000;
    std::optional<int> peak_current_01a;
    bool allow_motion = false;
    bool follow_master = false;
    bool include_in_system_enable = true;
    bool include_in_system_quick_stop = true;
    std::optional<DcConfig> dc;
};

inline AxisJson linear_as_axis(const LinearAxisJson& L)
{
    AxisJson a;
    a.enabled = L.enabled;
    a.alias = L.alias;
    a.position = L.position;
    a.vendor = L.vendor;
    a.product = L.product;
    a.revision = L.revision;
    a.unit = L.unit;
    a.input_scale_factor = L.input_scale_factor;
    a.input_scale_op = L.input_scale_op;
    a.soft_limit_forward = L.soft_limit_forward;
    a.soft_limit_reverse = L.soft_limit_reverse;
    a.zero_counts = L.zero_counts;
    a.direction = L.direction;
    a.max_speed = L.max_speed;
    a.max_accel = L.max_accel;
    a.allow_motion = L.allow_motion;
    a.dc = L.dc;
    return a;
}

struct AppJson {
    int version = 0;
    bool ethercat = false;
    int master_index = 0;
    uint32_t cycle_ns = 1000000;
    QString log_dir;
    RealtimeJson rt;
    int queue_capacity = 32;
    uint64_t default_deadline_ns = 200000000ull;
    QVector<AxisJson> axes;
    LinearAxisJson linear;
    bool has_linear = false;
    IoJson io;
    QVector<DispBusJson> buses;
    AutoTestJson auto_test;
    QString error;
};

/* version==1 才按 EtherCAT 方案解析。失败时 error 含 JSON 路径。 */
AppJson load_app_json(const QByteArray& bytes);

inline double axis_effective_factor(const AxisJson& ax)
{
    if (ax.input_scale_factor && *ax.input_scale_factor > 0)
        return *ax.input_scale_factor;
    if (ax.counts_per_unit && *ax.counts_per_unit != 0)
        return std::abs(*ax.counts_per_unit);
    return 1.0;
}

inline InputScaleOp axis_effective_op(const AxisJson& ax)
{
    return ax.input_scale_op;
}

inline bool axis_unit_is_counts(const AxisJson& ax)
{
    QString u = ax.unit.trimmed().toLower();
    if (u == "mm" || u == "millimeter" || u == "millimetre") return false;
    if (ax.input_scale_factor && *ax.input_scale_factor > 0 && *ax.input_scale_factor != 1.0) {
        if (u == "counts" || u == "count" || u == "encoder") return true;
        if (!u.isEmpty()) return false;
    }
    if (ax.counts_per_unit && *ax.counts_per_unit != 0) return false;
    return u.isEmpty() || u == "counts" || u == "count" || u == "encoder";
}

inline QString axis_unit_suffix(const AxisJson& ax)
{
    QString u = ax.unit.trimmed();
    if (u.isEmpty())
        u = axis_unit_is_counts(ax) ? QString("counts") : QString("mm");
    if (u.startsWith(' ')) return u;
    return QString(" ") + u;
}

inline int axis_display_decimals(const AxisJson& ax)
{
    return user_unit_decimals(axis_effective_op(ax), axis_effective_factor(ax), axis_unit_is_counts(ax));
}

inline bool axis_user_to_rel_counts(const AxisJson& ax, double user, int32_t& out)
{
    return user_to_rel_counts(axis_effective_op(ax), axis_effective_factor(ax), user, out);
}

inline double axis_rel_counts_to_user(const AxisJson& ax, int32_t rel)
{
    return rel_counts_to_user(axis_effective_op(ax), axis_effective_factor(ax), rel);
}

inline double axis_actual_to_user(const AxisJson& ax, int32_t actual, int32_t zero)
{
    bool ok = true;
    int32_t rel = rel_s_from_actual(actual, zero, ax.direction, ok);
    if (!ok) return 0;
    return axis_rel_counts_to_user(ax, rel);
}

inline double axis_soft_limit_forward(const AxisJson& ax)
{
    if (ax.soft_limit_forward) return *ax.soft_limit_forward;
    return axis_unit_is_counts(ax) ? 100000.0 : 60.0;
}

inline double axis_soft_limit_reverse(const AxisJson& ax)
{
    if (ax.soft_limit_reverse) return *ax.soft_limit_reverse;
    return axis_unit_is_counts(ax) ? -100000.0 : -60.0;
}

/* 到位窗口与界面小数位统一：窗口 = 10^{-decimals} 用户单位。
   比较在计数域用实际误差，不用四舍五入后的显示值。
   例如目标 1.0、实测 0.99999，在 4 位小数窗口内视为到位。
   整数/counts 显示时回退 kPositionArrivalTolCountsFallback。
   连续 kPositionArrivalStreak 个周期落入窗口后锁存，忽略后续抖动。 */
constexpr int kPositionArrivalStreak = 5;
constexpr int32_t kPositionArrivalTolCountsFallback = 2;

inline double axis_arrival_tol_user(const AxisJson& ax)
{
    const int d = axis_display_decimals(ax);
    if (d <= 0) return 0.0;
    return std::pow(10.0, -(double)d);
}

/* 按误差判断是否到位（用户单位），带微小余量避免 1.0 与 0.99999 这类浮点边界。 */
inline bool position_arrived_user(double actual, double target, int decimals) noexcept
{
    if (!std::isfinite(actual) || !std::isfinite(target)) return false;
    const double tol = (decimals <= 0) ? 1.0 : std::pow(10.0, -(double)decimals);
    const double slack = tol * 1e-6 + 1e-15;
    return std::fabs(actual - target) <= (tol + slack);
}

inline int32_t axis_arrival_tol_counts(const AxisJson& ax)
{
    const double tu = axis_arrival_tol_user(ax);
    if (!(tu > 0)) return kPositionArrivalTolCountsFallback;
    int32_t t = 0;
    if (axis_user_to_rel_counts(ax, tu, t) && t > 0)
        return t;
    return kPositionArrivalTolCountsFallback;
}

inline int32_t app_arrival_tol_counts(const AppJson& app)
{
    int32_t tol = 0;
    for (const auto& ax : app.axes) {
        if (!ax.enabled) continue;
        const int32_t t = axis_arrival_tol_counts(ax);
        if (t > tol) tol = t;
    }
    if (tol <= 0) return kPositionArrivalTolCountsFallback;
    return tol;
}

/* 把各轴 zeroCounts 写回已加载的配置文件（原子替换），保留其它键。失败时 error 非空。 */
bool save_axis_zero_counts(const QString& path, const int32_t zero[2], QString& error);
bool save_linear_zero_counts(const QString& path, int32_t zero, QString& error);

/* 校验自动实验四参数（软限位、步长、轮数、停留）。通过时返回空串。 */
QString validate_auto_test(const AutoTestJson& t, const AppJson& app);
/* 原子写回 autoTest 段，保留文件内其它键。 */
bool save_auto_test_config(const QString& path, const AutoTestJson& t, QString& error);

#endif
