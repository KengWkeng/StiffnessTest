#include "app_config.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <cmath>

namespace {

bool finite_num(const QJsonValue& v)
{
    if (!v.isDouble()) return false;
    return std::isfinite(v.toDouble());
}

std::optional<uint32_t> parse_u32(const QJsonValue& v, QString& err, const QString& path)
{
    if (v.isNull() || v.isUndefined()) return std::nullopt;
    if (v.isDouble()) {
        double d = v.toDouble();
        if (d < 0 || d > 4294967295.0 || std::floor(d) != d) {
            err = path + " 不是合法无符号整数";
            return std::nullopt;
        }
        return (uint32_t)d;
    }
    if (v.isString()) {
        QString s = v.toString().trimmed();
        bool ok = false;
        uint32_t n = s.startsWith("0x") || s.startsWith("0X") ? s.toUInt(&ok, 16) : s.toUInt(&ok, 10);
        if (!ok) err = path + " 无法解析";
        return ok ? std::optional<uint32_t>(n) : std::nullopt;
    }
    err = path + " 类型不对";
    return std::nullopt;
}

std::optional<uint16_t> parse_alias(const QJsonValue& v, QString& err, const QString& path)
{
    if (v.isNull() || v.isUndefined()) return std::nullopt;
    auto n = parse_u32(v, err, path);
    if (!err.isEmpty()) return std::nullopt;
    if (!n) return std::nullopt;
    if (*n > 65535) {
        err = path + " 必须是 0..65535；0 表示按绝对环位置寻址，不是可匹配的站点别名";
        return std::nullopt;
    }
    return (uint16_t)*n;
}

TrajectoryMode parse_mode(const QString& s, QString& err, const QString& path)
{
    if (s == "none") return TRAJ_NONE;
    if (s == "trapezoidal") return TRAJ_TRAPEZOID;
    if (s == "s_curve") return TRAJ_S_CURVE;
    err = path + " 只能是 none、trapezoidal 或 s_curve";
    return TRAJ_NONE;
}

} // namespace

AppJson load_app_json(const QByteArray& bytes)
{
    AppJson cfg;
    QJsonParseError pe;
    QJsonDocument doc = QJsonDocument::fromJson(bytes, &pe);
    if (pe.error != QJsonParseError::NoError || !doc.isObject()) {
        cfg.error = QString("JSON 解析失败: %1").arg(pe.errorString());
        return cfg;
    }
    QJsonObject root = doc.object();
    if (!root.contains("version")) {
        cfg.version = 0;
        return cfg;
    }
    cfg.version = root.value("version").toInt();
    if (cfg.version != 1) {
        cfg.error = "version 只支持 1";
        return cfg;
    }
    cfg.ethercat = root.value("backend").toString() == "ethercat";
    QJsonObject ec = root.value("ethercat").toObject();
    cfg.master_index = ec.value("masterIndex").toInt(0);
    cfg.cycle_ns = (uint32_t)ec.value("cycleNs").toDouble(1000000);
    cfg.log_dir = ec.value("logDir").toString();
    QJsonObject rt = ec.value("realtime").toObject();
    cfg.rt.fifo_priority = rt.value("fifoPriority").toInt(80);
    if (!rt.value("cpuAffinity").isNull() && rt.contains("cpuAffinity")) {
        cfg.rt.cpu_affinity = rt.value("cpuAffinity").toInt();
    }
    cfg.rt.mlock = rt.value("mlock").toBool(true);
    cfg.rt.if_permission_denied = rt.value("ifPermissionDenied").toString("diagnostic-exchange-only");
    QJsonObject q = ec.value("commandQueue").toObject();
    cfg.queue_capacity = q.value("capacity").toInt(32);
    if (cfg.queue_capacity < 2) cfg.error = "ethercat.commandQueue.capacity 至少为 2";
    cfg.default_deadline_ns = (uint64_t)q.value("defaultDeadlineNs").toDouble(200000000);

    QVector<uint16_t> aliases;
    auto note_alias = [&](const std::optional<uint16_t>& a, const QString& path) {
        if (!a) return;
        if (aliases.contains(*a)) cfg.error = path + " 与其它设备 alias 重复";
        else aliases.push_back(*a);
    };

    int ai = 0;
    for (const auto& v : root.value("axes").toArray()) {
        QString base = QString("axes[%1]").arg(ai++);
        QJsonObject o = v.toObject();
        AxisJson ax;
        ax.enabled = o.value("enabled").toBool(false);
        if (!cfg.error.isEmpty()) return cfg;
        ax.alias = parse_alias(o.value("alias"), cfg.error, base + ".alias");
        if (!cfg.error.isEmpty()) return cfg;
        if (ax.alias && *ax.alias != 0)
            note_alias(ax.alias, base + ".alias");
        if (o.contains("position") && !o.value("position").isNull()) {
            auto p = parse_u32(o.value("position"), cfg.error, base + ".position");
            if (!cfg.error.isEmpty()) return cfg;
            if (!p || *p > 65535) {
                cfg.error = base + ".position 必须是 0..65535 的整数";
                return cfg;
            }
            ax.position = (uint16_t)*p;
        }
        if (!cfg.error.isEmpty()) return cfg;
        QJsonObject id = o.value("identity").toObject();
        ax.vendor = parse_u32(id.value("vendorId"), cfg.error, base + ".identity.vendorId");
        if (!cfg.error.isEmpty()) return cfg;
        ax.product = parse_u32(id.value("productCode"), cfg.error, base + ".identity.productCode");
        if (!cfg.error.isEmpty()) return cfg;
        ax.revision = parse_u32(id.value("revision"), cfg.error, base + ".identity.revision");
        if (!cfg.error.isEmpty()) return cfg;
        ax.unit = o.value("unit").toString();
        if (o.value("countsPerUnit").isNull() || !o.contains("countsPerUnit")) ax.counts_per_unit = std::nullopt;
        else if (!finite_num(o.value("countsPerUnit")) || o.value("countsPerUnit").toDouble() == 0) {
            cfg.error = base + ".countsPerUnit 必须是有限非零数或 null";
            return cfg;
        } else ax.counts_per_unit = o.value("countsPerUnit").toDouble();
        ax.direction = o.value("direction").toInt(1);
        if (ax.direction != 1 && ax.direction != -1) {
            cfg.error = base + ".direction 只能是 1 或 -1";
            return cfg;
        }
        ax.trajectory = parse_mode(o.value("trajectoryMode").toString("none"), cfg.error, base + ".trajectoryMode");
        if (!cfg.error.isEmpty()) return cfg;
        auto opt_pos = [&](const char* key, std::optional<double>& dst) {
            QJsonValue val = o.value(key);
            if (val.isNull() || val.isUndefined()) return;
            if (!finite_num(val) || val.toDouble() <= 0) cfg.error = base + "." + key + " 必须是有限正数或 null";
            else dst = val.toDouble();
        };
        opt_pos("maxSpeed", ax.max_speed);
        if (!cfg.error.isEmpty()) return cfg;
        opt_pos("maxAccel", ax.max_accel);
        if (!cfg.error.isEmpty()) return cfg;
        opt_pos("maxJerk", ax.max_jerk);
        if (!cfg.error.isEmpty()) return cfg;
        if (o.value("dc").isObject()) {
            QJsonObject d = o.value("dc").toObject();
            if (d.value("assignActivate").isNull() || d.value("sync0CycleNs").isNull() || d.value("sync0ShiftNs").isNull()) {
                cfg.error = base + ".dc 三项都要有值，否则用 null";
                return cfg;
            }
            DcConfig dc;
            auto aa = parse_u32(d.value("assignActivate"), cfg.error, base + ".dc.assignActivate");
            if (!cfg.error.isEmpty()) return cfg;
            if (!aa || *aa > 65535) {
                cfg.error = base + ".dc.assignActivate 必须是 0..65535 或十六进制字符串";
                return cfg;
            }
            dc.assign_activate = (uint16_t)*aa;
            if (!finite_num(d.value("sync0CycleNs")) || d.value("sync0CycleNs").toDouble() <= 0) {
                cfg.error = base + ".dc.sync0CycleNs 必须是有限正数";
                return cfg;
            }
            dc.sync0_cycle_ns = (uint32_t)d.value("sync0CycleNs").toDouble();
            if (d.value("sync0ShiftNs").isDouble())
                dc.sync0_shift_ns = (int32_t)d.value("sync0ShiftNs").toDouble();
            else {
                auto sh = parse_u32(d.value("sync0ShiftNs"), cfg.error, base + ".dc.sync0ShiftNs");
                if (!cfg.error.isEmpty()) return cfg;
                dc.sync0_shift_ns = sh ? (int32_t)*sh : 0;
            }
            ax.dc = dc;
        }
        if (ax.enabled) {
            if (!ax.alias) { cfg.error = base + ".alias 启用前必须填写 0 或 1..65535"; return cfg; }
            if (*ax.alias == 0 && !ax.position) {
                cfg.error = base + ".position 在 alias 为 0 时必须填写绝对环位置，禁止默认成 0";
                return cfg;
            }
            if (!ax.vendor || !ax.product || !ax.revision) { cfg.error = base + ".identity 启用前不能为 null"; return cfg; }
            if (ax.trajectory == TRAJ_S_CURVE && !ax.max_jerk) { cfg.error = base + ".maxJerk 在 s_curve 时必须是有限正数"; return cfg; }
        }
        ax.allow_motion = o.value("allowMotion").toBool(false);
        cfg.axes.push_back(ax);
    }

    QJsonObject io = root.value("io").toObject();
    cfg.io.enabled = io.value("enabled").toBool(false);
    cfg.io.alias = parse_alias(io.value("alias"), cfg.error, "io.alias");
    if (!cfg.error.isEmpty()) return cfg;
    if (cfg.io.alias && *cfg.io.alias != 0)
        note_alias(cfg.io.alias, "io.alias");
    if (io.contains("position") && !io.value("position").isNull()) {
        auto p = parse_u32(io.value("position"), cfg.error, "io.position");
        if (!cfg.error.isEmpty()) return cfg;
        if (!p || *p > 65535) {
            cfg.error = "io.position 必须是 0..65535 的整数";
            return cfg;
        }
        cfg.io.position = (uint16_t)*p;
    }
    if (!cfg.error.isEmpty()) return cfg;
    QJsonObject iid = io.value("identity").toObject();
    auto take_id = [&](const char* key, const char* path, std::optional<uint32_t>& dest) {
        if (!iid.contains(key) || iid.value(key).isNull()) return;
        dest = parse_u32(iid.value(key), cfg.error, path);
    };
    take_id("vendorId", "io.identity.vendorId", cfg.io.vendor);
    if (!cfg.error.isEmpty()) return cfg;
    take_id("productCode", "io.identity.productCode", cfg.io.product);
    if (!cfg.error.isEmpty()) return cfg;
    take_id("revision", "io.identity.revision", cfg.io.revision);
    if (!cfg.error.isEmpty()) return cfg;
    take_id("moduleIdent", "io.identity.moduleIdent", cfg.io.module_ident);
    if (!cfg.error.isEmpty()) return cfg;
    cfg.io.slot = io.value("slot").toInt(0);
    int ci = 0;
    for (const auto& cv : io.value("channels").toArray()) {
        if (ci >= 2) break;
        QJsonObject c = cv.toObject();
        QString bp = QString("io.channels[%1]").arg(ci);
        ForceChannelJson ch;
        auto num = [&](const char* k, double def) {
            if (!c.contains(k)) return def;
            if (!finite_num(c.value(k))) {
                cfg.error = bp + "." + k + " 必须是有限数";
                return def;
            }
            return c.value(k).toDouble();
        };
        ch.scale = num("scale", 1);
        ch.a = num("a", 0);
        ch.b = num("b", 0);
        ch.c = num("c", 1);
        ch.d = num("d", 0);
        if (!cfg.error.isEmpty()) return cfg;
        cfg.io.ch[ci++] = ch;
    }
    if (cfg.io.enabled && !cfg.io.alias) {
        cfg.error = "io.alias 启用前必须填写 0 或 1..65535；0 表示按绝对环位置寻址";
        return cfg;
    }
    if (cfg.io.enabled && cfg.io.alias && *cfg.io.alias == 0 && !cfg.io.position) {
        cfg.error = "io.position 在 alias 为 0 时必须填写绝对环位置，禁止默认成 0，以免配到位置 0 的伺服";
        return cfg;
    }
    if (cfg.io.enabled && (!cfg.io.vendor || !cfg.io.product || !cfg.io.revision || !cfg.io.module_ident)) {
        cfg.error = "io.identity 启用前 vendorId、productCode、revision、moduleIdent 不能为 null";
        return cfg;
    }

    int bi = 0;
    for (const auto& bv : root.value("displacement").toObject().value("buses").toArray()) {
        QString bp = QString("displacement.buses[%1]").arg(bi++);
        QJsonObject b = bv.toObject();
        DispBusJson bus;
        bus.enabled = b.value("enabled").toBool(false);
        bus.port = b.value("port").toString();
        bus.baud = b.value("baudRate").toInt(38400);
        bus.data_bits = b.value("dataBits").toInt(8);
        bus.parity = b.value("parity").toString("none");
        bus.stop_bits = b.value("stopBits").toInt(1);
        bus.frame_gap_ms = b.value("frameGapMs").toInt(30);
        bus.response_timeout_ms = b.value("responseTimeoutMs").toInt(200);
        bus.retries = b.value("retries").toInt(1);
        if (bus.retries < 0 || bus.response_timeout_ms < 0 || bus.frame_gap_ms < 0) {
            cfg.error = bp + " 超时、重试、帧间隔必须是非负整数";
            return cfg;
        }
        QVector<int> stations;
        int si = 0;
        for (const auto& sv : b.value("sensors").toArray()) {
            QJsonObject s = sv.toObject();
            DispSensorJson sen;
            sen.enabled = s.value("enabled").toBool(false);
            sen.name = s.value("name").toString();
            if (s.value("station").isNull() || !s.contains("station")) sen.station = std::nullopt;
            else sen.station = s.value("station").toInt();
            if (sen.enabled) {
                if (!sen.station || *sen.station < 1 || *sen.station > 247) {
                    cfg.error = bp + QString(".sensors[%1].station 启用时必须是 1..247").arg(si);
                    return cfg;
                }
                if (stations.contains(*sen.station)) {
                    cfg.error = bp + ".sensors 站号重复";
                    return cfg;
                }
                stations.push_back(*sen.station);
            }
            bus.sensors.push_back(sen);
            ++si;
        }
        if (bus.enabled && bus.port.isEmpty()) {
            cfg.error = bp + ".port 启用时不能为空";
            return cfg;
        }
        cfg.buses.push_back(bus);
    }
    return cfg;
}
