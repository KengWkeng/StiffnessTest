#ifndef STIFFNESS_APP_CONFIG_H
#define STIFFNESS_APP_CONFIG_H

#include "trajectory.h"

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
    std::optional<double> counts_per_unit;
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
    QString error;
};

/* version==1 才按 EtherCAT 方案解析。失败时 error 含 JSON 路径。 */
AppJson load_app_json(const QByteArray& bytes);

#endif
