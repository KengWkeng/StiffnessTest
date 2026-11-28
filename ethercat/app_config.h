#ifndef STIFFNESS_APP_CONFIG_H
#define STIFFNESS_APP_CONFIG_H

#include "trajectory.h"
#include "axis_units.h"

#include <QString>
#include <QVector>
#include <cstdint>
#include <optional>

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

/* 把各轴 zeroCounts 写回已加载的配置文件（原子替换），保留其它键。失败时 error 非空。 */
bool save_axis_zero_counts(const QString& path, const int32_t zero[2], QString& error);

/* 校验自动实验四参数（软限位、步长、轮数、停留）。通过时返回空串。 */
QString validate_auto_test(const AutoTestJson& t, const AppJson& app);
/* 原子写回 autoTest 段，保留文件内其它键。 */
bool save_auto_test_config(const QString& path, const AutoTestJson& t, QString& error);

#endif
