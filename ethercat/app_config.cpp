#include "app_config.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QFile>
#include <QSaveFile>
#include <QDir>
#include <QJsonValue>
#include <cmath>
#include <algorithm>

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
        if (o.contains("inputScaleOp") && !o.value("inputScaleOp").isNull()) {
            QString op = o.value("inputScaleOp").toString().trimmed().toLower();
            if (op == "multiply" || op == "mul" || op == "*") ax.input_scale_op = InputScaleOp::Multiply;
            else if (op == "divide" || op == "div" || op == "/") ax.input_scale_op = InputScaleOp::Divide;
            else {
                cfg.error = base + ".inputScaleOp 只能是 multiply 或 divide";
                return cfg;
            }
        }
        if (o.contains("inputScaleFactor") && !o.value("inputScaleFactor").isNull()) {
            if (!finite_num(o.value("inputScaleFactor")) || o.value("inputScaleFactor").toDouble() <= 0) {
                cfg.error = base + ".inputScaleFactor 必须是有限正数或 null";
                return cfg;
            }
            ax.input_scale_factor = o.value("inputScaleFactor").toDouble();
        }
        auto opt_finite = [&](const char* key, std::optional<double>& dst) {
            QJsonValue val = o.value(key);
            if (!o.contains(key) || val.isNull() || val.isUndefined()) return;
            if (!finite_num(val)) cfg.error = base + "." + key + " 必须是有限数或 null";
            else dst = val.toDouble();
        };
        opt_finite("softLimitForward", ax.soft_limit_forward);
        if (!cfg.error.isEmpty()) return cfg;
        opt_finite("softLimitReverse", ax.soft_limit_reverse);
        if (!cfg.error.isEmpty()) return cfg;
        if (ax.soft_limit_forward && ax.soft_limit_reverse && *ax.soft_limit_forward < *ax.soft_limit_reverse) {
            cfg.error = base + ".softLimitForward 不能小于 softLimitReverse";
            return cfg;
        }
        if (o.contains("zeroCounts") && !o.value("zeroCounts").isNull()) {
            QJsonValue zv = o.value("zeroCounts");
            if (!zv.isDouble() || !std::isfinite(zv.toDouble()) || std::floor(zv.toDouble()) != zv.toDouble()) {
                cfg.error = base + ".zeroCounts 必须是整数或 null";
                return cfg;
            }
            double zd = zv.toDouble();
            if (zd > 2147483647.0 || zd < -2147483648.0) {
                cfg.error = base + ".zeroCounts 超出 int32 范围";
                return cfg;
            }
            ax.zero_counts = (int32_t)zd;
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

    if (root.contains("linearAxis")) {
        if (!root.value("linearAxis").isObject()) {
            cfg.error = "linearAxis 必须是对象或省略";
            return cfg;
        }
        QJsonObject o = root.value("linearAxis").toObject();
        const QString base = QStringLiteral("linearAxis");
        cfg.has_linear = true;
        LinearAxisJson& ax = cfg.linear;
        ax.enabled = o.value("enabled").toBool(false);
        if (o.contains("displayName") && !o.value("displayName").isNull()) {
            QString n = o.value("displayName").toString().trimmed();
            if (!n.isEmpty()) ax.display_name = n;
        }
        ax.alias = parse_alias(o.value("alias"), cfg.error, base + ".alias");
        if (!cfg.error.isEmpty()) return cfg;
        if (ax.alias && *ax.alias != 0)
            note_alias(ax.alias, base + ".alias");
        if (o.contains("position") && !o.value("position").isNull()) {
            auto p = parse_u32(o.value("position"), cfg.error, base + ".position");
            if (!cfg.error.isEmpty()) return cfg;
            if (!p || *p > 65535) { cfg.error = base + ".position 必须是 0..65535 的整数"; return cfg; }
            ax.position = (uint16_t)*p;
        }
        QJsonObject id = o.value("identity").toObject();
        if (o.contains("identity") && !o.value("identity").isObject() && !o.value("identity").isNull()) {
            cfg.error = base + ".identity 必须是对象或 null";
            return cfg;
        }
        if (!id.isEmpty()) {
            if (id.contains("vendorId") && !id.value("vendorId").isNull())
                ax.vendor = parse_u32(id.value("vendorId"), cfg.error, base + ".identity.vendorId");
            if (!cfg.error.isEmpty()) return cfg;
            if (id.contains("productCode") && !id.value("productCode").isNull())
                ax.product = parse_u32(id.value("productCode"), cfg.error, base + ".identity.productCode");
            if (!cfg.error.isEmpty()) return cfg;
            if (id.contains("revision") && !id.value("revision").isNull())
                ax.revision = parse_u32(id.value("revision"), cfg.error, base + ".identity.revision");
            if (!cfg.error.isEmpty()) return cfg;
        }
        ax.unit = o.value("unit").toString("counts");
        if (o.contains("inputScaleOp") && !o.value("inputScaleOp").isNull()) {
            QString op = o.value("inputScaleOp").toString().trimmed().toLower();
            if (op == "multiply" || op == "mul" || op == "*") ax.input_scale_op = InputScaleOp::Multiply;
            else if (op == "divide" || op == "div" || op == "/") ax.input_scale_op = InputScaleOp::Divide;
            else { cfg.error = base + ".inputScaleOp 只能是 multiply 或 divide"; return cfg; }
        }
        if (o.contains("inputScaleFactor") && !o.value("inputScaleFactor").isNull()) {
            if (!finite_num(o.value("inputScaleFactor")) || o.value("inputScaleFactor").toDouble() <= 0) {
                cfg.error = base + ".inputScaleFactor 必须是有限正数或 null";
                return cfg;
            }
            ax.input_scale_factor = o.value("inputScaleFactor").toDouble();
        }
        auto opt_finite = [&](const char* key, std::optional<double>& dst) {
            QJsonValue val = o.value(key);
            if (!o.contains(key) || val.isNull() || val.isUndefined()) return;
            if (!finite_num(val)) cfg.error = base + "." + key + " 必须是有限数或 null";
            else dst = val.toDouble();
        };
        opt_finite("softLimitForward", ax.soft_limit_forward);
        if (!cfg.error.isEmpty()) return cfg;
        opt_finite("softLimitReverse", ax.soft_limit_reverse);
        if (!cfg.error.isEmpty()) return cfg;
        if (ax.soft_limit_forward && ax.soft_limit_reverse && *ax.soft_limit_forward < *ax.soft_limit_reverse) {
            cfg.error = base + ".softLimitForward 不能小于 softLimitReverse";
            return cfg;
        }
        if (o.contains("zeroCounts") && !o.value("zeroCounts").isNull()) {
            QJsonValue zv = o.value("zeroCounts");
            if (!zv.isDouble() || !std::isfinite(zv.toDouble()) || std::floor(zv.toDouble()) != zv.toDouble()) {
                cfg.error = base + ".zeroCounts 必须是整数或 null";
                return cfg;
            }
            double zd = zv.toDouble();
            if (zd > 2147483647.0 || zd < -2147483648.0) {
                cfg.error = base + ".zeroCounts 超出 int32 范围";
                return cfg;
            }
            ax.zero_counts = (int32_t)zd;
        }
        ax.direction = o.value("direction").toInt(1);
        if (ax.direction != 1 && ax.direction != -1) {
            cfg.error = base + ".direction 只能是 1 或 -1";
            return cfg;
        }
        auto opt_pos = [&](const char* key, std::optional<double>& dst) {
            QJsonValue val = o.value(key);
            if (!o.contains(key) || val.isNull() || val.isUndefined()) return;
            if (!finite_num(val) || val.toDouble() <= 0) cfg.error = base + "." + key + " 必须是有限正数或 null";
            else dst = val.toDouble();
        };
        opt_pos("maxSpeed", ax.max_speed);
        if (!cfg.error.isEmpty()) return cfg;
        opt_pos("maxAccel", ax.max_accel);
        if (!cfg.error.isEmpty()) return cfg;
        opt_pos("maxDecel", ax.max_decel);
        if (!cfg.error.isEmpty()) return cfg;
        opt_pos("jogSpeed", ax.jog_speed);
        if (!cfg.error.isEmpty()) return cfg;
        if (o.contains("pulsesPerRev") && !o.value("pulsesPerRev").isNull()) {
            auto pr = parse_u32(o.value("pulsesPerRev"), cfg.error, base + ".pulsesPerRev");
            if (!cfg.error.isEmpty()) return cfg;
            if (!pr || *pr < 200 || *pr > 51200) {
                cfg.error = base + ".pulsesPerRev 必须在 200..51200（手册细分范围）";
                return cfg;
            }
            ax.pulses_per_rev = *pr;
        }
        std::optional<int> cur01, cur_from_a;
        if (o.contains("peakCurrent01A") && !o.value("peakCurrent01A").isNull()) {
            auto c = parse_u32(o.value("peakCurrent01A"), cfg.error, base + ".peakCurrent01A");
            if (!cfg.error.isEmpty()) return cfg;
            if (!c || *c < 1 || *c > 30) {
                cfg.error = base + ".peakCurrent01A 必须是 1..30（0.1 A 单位，EC503 峰值电流最大 3.0 A）";
                return cfg;
            }
            cur01 = (int)*c;
        }
        if (o.contains("peakCurrentA") && !o.value("peakCurrentA").isNull()) {
            if (!finite_num(o.value("peakCurrentA")) || o.value("peakCurrentA").toDouble() <= 0) {
                cfg.error = base + ".peakCurrentA 必须是有限正数或 null";
                return cfg;
            }
            double amps = o.value("peakCurrentA").toDouble();
            int q = (int)std::llround(amps * 10.0);
            if (q < 1 || q > 30) {
                cfg.error = base + ".peakCurrentA 换算后超出 EC503 峰值电流 0.1~3.0 A";
                return cfg;
            }
            cur_from_a = q;
        }
        if (cur01 && cur_from_a && *cur01 != *cur_from_a) {
            cfg.error = base + ".peakCurrentA 与 peakCurrent01A 不一致（0x2000 单位 0.1 A）";
            return cfg;
        }
        if (cur01) ax.peak_current_01a = *cur01;
        else if (cur_from_a) ax.peak_current_01a = *cur_from_a;
        ax.follow_master = o.value("followMaster").toBool(false);
        if (ax.follow_master) {
            cfg.error = base + ".followMaster 必须为 false（直线步进不得跟随虚拟主轴）";
            return cfg;
        }
        ax.include_in_system_enable = o.value("includeInSystemEnable").toBool(true);
        ax.include_in_system_quick_stop = o.value("includeInSystemQuickStop").toBool(true);
        ax.allow_motion = o.value("allowMotion").toBool(false);
        if (o.value("dc").isObject()) {
            QJsonObject d = o.value("dc").toObject();
            if (d.value("assignActivate").isNull() || d.value("sync0CycleNs").isNull() || d.value("sync0ShiftNs").isNull()) {
                cfg.error = base + ".dc 三项都要有值，否则用 null";
                return cfg;
            }
            DcConfig dc;
            auto aa = parse_u32(d.value("assignActivate"), cfg.error, base + ".dc.assignActivate");
            if (!cfg.error.isEmpty()) return cfg;
            if (!aa) { cfg.error = base + ".dc.assignActivate 无效"; return cfg; }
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
        /* 缺省：导程未定前用 counts 与 1:1 脉冲。速度单位与 unit 相同。 */
        if (ax.unit.trimmed().isEmpty()) ax.unit = QStringLiteral("counts");
        if (!ax.input_scale_factor) ax.input_scale_factor = 1.0;
        if (!ax.max_speed) ax.max_speed = 50000;
        if (!ax.max_accel) ax.max_accel = 4000;
        if (!ax.max_decel) ax.max_decel = ax.max_accel;
        if (!ax.jog_speed) ax.jog_speed = 10000;
        if (!ax.soft_limit_forward) ax.soft_limit_forward = 100000;
        if (!ax.soft_limit_reverse) ax.soft_limit_reverse = -100000;
        if (ax.jog_speed && ax.max_speed && *ax.jog_speed > *ax.max_speed) {
            cfg.error = base + ".jogSpeed 不能大于 maxSpeed";
            return cfg;
        }
        if (ax.enabled) {
            if (!ax.alias) { cfg.error = base + ".alias 启用前必须填写 0 或 1..65535"; return cfg; }
            if (*ax.alias == 0 && !ax.position) {
                cfg.error = base + ".position 在 alias 为 0 时必须填写绝对环位置，禁止默认成 0";
                return cfg;
            }
            if (!ax.vendor || !ax.product || !ax.revision) {
                cfg.error = base + ".identity 启用前不能为 null";
                return cfg;
            }
            if (!ax.peak_current_01a) {
                cfg.error = base + " 启用前必须填写 peakCurrentA 或 peakCurrent01A（0x2000 峰值电流，0.1 A）";
                return cfg;
            }
        }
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

    if (root.contains("autoTest") && root.value("autoTest").isObject()) {
        QJsonObject at = root.value("autoTest").toObject();
        auto take_pos = [&](const char* key, double& dest) {
            if (!at.contains(key) || at.value(key).isNull()) return;
            if (!finite_num(at.value(key))) {
                cfg.error = QString("autoTest.%1 必须是有限数").arg(key);
                return;
            }
            dest = at.value(key).toDouble();
        };
        take_pos("endPosition", cfg.auto_test.end_position);
        if (!cfg.error.isEmpty()) return cfg;
        take_pos("stepInterval", cfg.auto_test.step_interval);
        if (!cfg.error.isEmpty()) return cfg;
        if (at.contains("rounds") && !at.value("rounds").isNull()) {
            if (!at.value("rounds").isDouble() || at.value("rounds").toInt() != at.value("rounds").toDouble()) {
                /* Qt 把整数也读成 Double；允许整数值。 */
            }
            double r = at.value("rounds").toDouble();
            if (!std::isfinite(r) || std::floor(r) != r || r < 1 || r > 1000000) {
                cfg.error = "autoTest.rounds 必须是 1..1000000 的整数";
                return cfg;
            }
            cfg.auto_test.rounds = (int)r;
        }
        if (at.contains("dwellTimeMs") && !at.value("dwellTimeMs").isNull()) {
            double d = at.value("dwellTimeMs").toDouble();
            if (!std::isfinite(d) || std::floor(d) != d || d < 0 || d > 86400000) {
                cfg.error = "autoTest.dwellTimeMs 必须是 0..86400000 的整数";
                return cfg;
            }
            cfg.auto_test.dwell_time_ms = (int)d;
        }
        QString verr = validate_auto_test(cfg.auto_test, cfg);
        if (!verr.isEmpty()) {
            cfg.error = "autoTest: " + verr;
            return cfg;
        }
    }
    return cfg;
}

QString validate_auto_test(const AutoTestJson& t, const AppJson& app)
{
    if (!std::isfinite(t.end_position) || !std::isfinite(t.step_interval))
        return QStringLiteral("终点位置和分度值必须是有限数");
    if (!(t.step_interval > 0))
        return QStringLiteral("分度值必须大于 0");
    if (t.rounds < 1)
        return QStringLiteral("测试轮数必须是正整数");
    if (t.dwell_time_ms < 0)
        return QStringLiteral("停留时间不能为负");
    const int steps = (int)std::floor(std::abs(t.end_position) / t.step_interval + 1e-12);
    if (steps < 1)
        return QStringLiteral("终点位置的绝对值必须不小于分度值（至少一步）");
    bool any = false;
    double lo = 0, hi = 0;
    for (const auto& ax : app.axes) {
        if (!ax.enabled) continue;
        const double r = axis_soft_limit_reverse(ax);
        const double f = axis_soft_limit_forward(ax);
        if (!any) { lo = r; hi = f; any = true; }
        else { lo = std::max(lo, r); hi = std::min(hi, f); }
    }
    if (!any && !app.axes.isEmpty()) {
        lo = axis_soft_limit_reverse(app.axes.first());
        hi = axis_soft_limit_forward(app.axes.first());
        any = true;
    }
    if (any && (t.end_position < lo || t.end_position > hi))
        return QString("终点位置超出软限位 [%1, %2]").arg(lo, 0, 'g', 12).arg(hi, 0, 'g', 12);
    return {};
}

bool save_auto_test_config(const QString& path, const AutoTestJson& t, QString& error)
{
    error.clear();
    QFile in(path);
    if (!in.open(QIODevice::ReadOnly)) {
        error = QString("无法打开配置文件写回自动实验参数: %1").arg(path);
        return false;
    }
    QByteArray raw = in.readAll();
    in.close();
    QJsonParseError pe;
    QJsonDocument doc = QJsonDocument::fromJson(raw, &pe);
    if (pe.error != QJsonParseError::NoError || !doc.isObject()) {
        error = QString("写回自动实验参数时 JSON 解析失败: %1").arg(pe.errorString());
        return false;
    }
    QJsonObject root = doc.object();
    QJsonObject at;
    at.insert("endPosition", t.end_position);
    at.insert("stepInterval", t.step_interval);
    at.insert("rounds", t.rounds);
    at.insert("dwellTimeMs", t.dwell_time_ms);
    root.insert("autoTest", at);
    doc.setObject(root);
    QSaveFile out(path);
    if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        error = QString("无法写入配置文件: %1").arg(path);
        return false;
    }
    QByteArray bytes = doc.toJson(QJsonDocument::Indented);
    if (out.write(bytes) != bytes.size()) {
        error = "写回自动实验参数时写入不完整";
        out.cancelWriting();
        return false;
    }
    if (!out.commit()) {
        error = QString("提交配置文件失败: %1").arg(out.errorString());
        return false;
    }
    return true;
}


bool save_axis_zero_counts(const QString& path, const int32_t zero[2], QString& error)
{
    error.clear();
    QFile in(path);
    if (!in.open(QIODevice::ReadOnly)) {
        error = QString("无法打开配置文件写回零点: %1").arg(path);
        return false;
    }
    QByteArray raw = in.readAll();
    in.close();
    QJsonParseError pe;
    QJsonDocument doc = QJsonDocument::fromJson(raw, &pe);
    if (pe.error != QJsonParseError::NoError || !doc.isObject()) {
        error = QString("写回零点时 JSON 解析失败: %1").arg(pe.errorString());
        return false;
    }
    QJsonObject root = doc.object();
    QJsonArray axes = root.value("axes").toArray();
    if (axes.isEmpty()) {
        error = "配置没有 axes，无法写回 zeroCounts";
        return false;
    }
    for (int i = 0; i < axes.size() && i < 2; ++i) {
        QJsonObject o = axes[i].toObject();
        o.insert("zeroCounts", (double)zero[i]);
        axes[i] = o;
    }
    root.insert("axes", axes);
    doc.setObject(root);
    QSaveFile out(path);
    if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        error = QString("无法写入配置文件: %1").arg(path);
        return false;
    }
    QByteArray bytes = doc.toJson(QJsonDocument::Indented);
    if (out.write(bytes) != bytes.size()) {
        error = "写回 zeroCounts 时写入不完整";
        out.cancelWriting();
        return false;
    }
    if (!out.commit()) {
        error = QString("提交配置文件失败: %1").arg(out.errorString());
        return false;
    }
    return true;
}

bool save_linear_zero_counts(const QString& path, int32_t zero, QString& error)
{
    error.clear();
    QFile in(path);
    if (!in.open(QIODevice::ReadOnly)) {
        error = QString("无法打开配置文件写回直线轴零点: %1").arg(path);
        return false;
    }
    QByteArray raw = in.readAll();
    in.close();
    QJsonParseError pe;
    QJsonDocument doc = QJsonDocument::fromJson(raw, &pe);
    if (pe.error != QJsonParseError::NoError || !doc.isObject()) {
        error = QString("写回直线轴零点时 JSON 解析失败: %1").arg(pe.errorString());
        return false;
    }
    QJsonObject root = doc.object();
    if (!root.contains("linearAxis") || !root.value("linearAxis").isObject()) {
        error = "配置没有 linearAxis，无法写回 zeroCounts";
        return false;
    }
    QJsonObject o = root.value("linearAxis").toObject();
    o.insert("zeroCounts", (double)zero);
    root.insert("linearAxis", o);
    doc.setObject(root);
    QSaveFile out(path);
    if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        error = QString("无法写入配置文件: %1").arg(path);
        return false;
    }
    QByteArray bytes = doc.toJson(QJsonDocument::Indented);
    if (out.write(bytes) != bytes.size()) {
        error = "写回 linearAxis.zeroCounts 时写入不完整";
        out.cancelWriting();
        return false;
    }
    if (!out.commit()) {
        error = QString("提交配置文件失败: %1").arg(out.errorString());
        return false;
    }
    return true;
}
