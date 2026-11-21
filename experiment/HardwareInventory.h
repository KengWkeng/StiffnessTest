#ifndef HARDWAREINVENTORY_H
#define HARDWAREINVENTORY_H

#include <QJsonArray>
#include <QJsonObject>
#include <QSet>
#include <QRegularExpression>
#include <QString>
#include <cmath>
#include "HardwareCalibration.h"
#include "PlanningConfig.h"

// 设备清单仅描述并校验，不创建主站、不访问总线；未知项必须显式为 null。
// 当前版本有意只允许只读调试。以后增加运动配置必须单独实现运行时互锁。
struct HardwareInventory {
    QJsonObject document;

    static bool historicalFlagsSafe(const QJsonValue &v) {
        if (v.isArray()) { for (const auto &x:v.toArray()) if (!historicalFlagsSafe(x)) return false; }
        if (v.isObject()) {
            const auto o=v.toObject();
            const QSet<QString> forbidden{"runtimeFeedbackValid","cyclicFeedbackValid","runtimeSampleValid",
                "dualAxisReady","measurementReady","motionReady"};
            for (auto i=o.begin();i!=o.end();++i)
                if ((forbidden.contains(i.key()) && i.value()!=QJsonValue(false) && !i.value().isNull()) ||
                    !historicalFlagsSafe(i.value())) return false;
        }
        return true;
    }
    static bool parse(const QJsonObject &root, HardwareInventory &output, QString &error)
    {
        auto fail = [&error](const QString &s) { error = s; return false; };
        auto integer = [](const QJsonValue &v, double lo, double hi) {
            return v.isDouble() && std::isfinite(v.toDouble()) &&
                   v.toDouble() >= lo && v.toDouble() <= hi &&
                   std::floor(v.toDouble()) == v.toDouble();
        };
        auto nullableNumber = [](const QJsonValue &v, bool positive) {
            return v.isNull() || (v.isDouble() && std::isfinite(v.toDouble()) &&
                                  (!positive || v.toDouble() > 0));
        };
        if (!integer(root.value("schemaVersion"), 1, 2) ||
            root.value("profileMode") != QJsonValue("ethercat_read_only"))
            return fail("不支持的设备清单版本或模式");
        for (const auto &key:{"observation","fieldObservation"})
            if (!historicalFlagsSafe(root.value(key))) return fail("历史观测不能声明实时有效或就绪");
        const bool version2 = root.value("schemaVersion").toInt() == 2;
        const auto guard = root.value("commissioning").toObject();
        if (guard.value("readOnly") != QJsonValue(true) ||
            guard.value("motionEnabled") != QJsonValue(false) ||
            guard.value("autoEnable") != QJsonValue(false) ||
            guard.value("autoHome") != QJsonValue(false))
            return fail("当前设备清单必须显式关闭运动、自动使能和回零，并设为只读");
        if (root.value("serialPort").toObject().value("enabled") != QJsonValue(false))
            return fail("EtherCAT 只读清单必须显式禁用串口");
        // 不允许与旧的 Modbus 硬件配置混装，避免误建串口设备。
        for (const auto &key : {"motors", "loadCell", "displacementSensors"})
            if (root.contains(key)) return fail("不得在 EtherCAT 清单中混入旧串口设备段");
        const auto ec = root.value("ethercat").toObject();
        if (!integer(ec.value("masterIndex"), 0, 65535) ||
            !ec.value("masterIndexVerified").isBool() || !ec.value("devices").isArray())
            return fail("主站编号、核验标记或设备数组不合法");
        if (version2 && root.contains("observation") &&
            root.value("observation").toObject().value("cyclicFeedbackValid")!=QJsonValue(false))
            return fail("历史观测不能充当周期采样有效位");
        QSet<QString> ids, addresses, verifiedDevices;
        QJsonObject kinds;
        const auto devices = ec.value("devices").toArray();
        if (devices.isEmpty()) return fail("设备清单不能为空");
        for (const auto &item : devices) {
            if (!item.isObject()) return fail("设备项必须是对象");
            const auto o = item.toObject();
            if (!historicalFlagsSafe(o.value("observation"))) return fail("设备历史观测不能声明实时有效或就绪");
            const auto id = o.value("id").toString();
            const auto kind = o.value("kind").toString();
            if (id.isEmpty() || ids.contains(id) ||
                (kind != "cia402_servo" && kind != "analog_input"))
                return fail("设备 ID 重复/为空或设备类型不支持");
            if (!o.value("expectedPresent").isBool() || !o.value("identityVerified").isBool() ||
                !o.value("match").isObject()) return fail("设备核验标记或匹配条件缺失");
            if (version2 && !o.value("enabled").isBool()) return fail("版本2设备须显式配置 enabled");
            if (version2 && o.contains("observation")) {
                const auto observed=o.value("observation").toObject();
                const QSet<QString> presence{"present","missing","unverified"};
                if (!presence.contains(observed.value("presence").toString()) ||
                    observed.value("cyclicFeedbackValid")!=QJsonValue(false))
                    return fail("历史设备观测不能声称周期反馈有效");
            }
            ids.insert(id); kinds.insert(id, kind);
            if (o.value("identityVerified").toBool()) verifiedDevices.insert(id);
            const auto m = o.value("match").toObject();
            for (const auto &key : {"alias", "position"}) {
                const auto v = m.value(key);
                if (!v.isNull() && !integer(v, 0, 65535))
                    return fail("alias/position 必须是非负整数或显式 null");
            }
            for (const auto &key : {"vendorId", "productCode", "revision", "serialNumber"}) {
                const auto v = m.value(key);
                if (!v.isNull()) {
                    const auto text=v.toString();
                    const QRegularExpression identityPattern("^(0x[0-9a-fA-F]{1,8}|[0-9]{1,10})$");
                    bool ok=false;
                    const auto number=text.toULongLong(&ok,text.startsWith("0x")?16:10);
                    if (!v.isString() || !identityPattern.match(text).hasMatch() || !ok || number>0xffffffffULL)
                        return fail("身份字段必须是32位十六进制/十进制字符串或显式 null");
                }
            }
            // alias=0 不唯一；只比较已绑定的 alias+position，不能仅凭 alias 选设备。
            if (!m.value("position").isNull() && !m.value("alias").isNull()) {
                const auto address = QString::number(m.value("alias").toInt()) + ":" +
                                     QString::number(m.value("position").toInt());
                if (addresses.contains(address)) return fail("设备 alias+position 重复");
                addresses.insert(address);
            }
            if (version2 && o.value("identityVerified").toBool() &&
                (m.value("revision").isNull() || m.value("serialNumber").isNull()))
                return fail("版本2已核验设备须保留实测修订和序列号（包括有效零值）");
            if (o.value("identityVerified").toBool() &&
                (m.value("position").isNull() || m.value("alias").isNull() ||
                 m.value("vendorId").isNull() || m.value("productCode").isNull()))
                return fail("已核验身份必须有拓扑地址、厂商和产品标识");
        }
        QSet<QString> boundAxes, boundChannels;
        for (const auto &section : {"axes", "forceInputs"}) {
            if (!root.value(section).isArray() || root.value(section).toArray().isEmpty())
                return fail("轴和力通道必须是非空数组");
            QSet<QString> names;
            for (const auto &v : root.value(section).toArray()) {
                if (!v.isObject()) return fail("信号项必须为对象");
                const auto o = v.toObject();
                if (!historicalFlagsSafe(o.value("observation"))) return fail("信号历史观测不能声明实时有效或就绪");
                const auto id = o.value("id").toString();
                if (id.isEmpty() || names.contains(id) || !o.value("pdoVerified").isBool())
                    return fail("信号 ID 或 PDO 核验标记不合法");
                names.insert(id);
                const auto device = o.value("deviceId");
                if (!device.isNull() && (!device.isString() || !ids.contains(device.toString())))
                    return fail("信号引用了不存在的设备；未绑定必须显式 null");
                const bool axis = QString(section) == "axes";
                if (version2 && !o.value("enabled").isBool()) return fail("版本2信号须显式配置 enabled");
                if (!device.isNull() && kinds.value(device.toString()).toString() !=
                    (axis ? "cia402_servo" : "analog_input"))
                    return fail("信号与设备类型不匹配");
                if (axis) {
                    if (!hardware_config::validatePlanning(o.value("planning"),error)) return false;
                    if (o.value("positionSource") != QJsonValue("servo_encoder") ||
                        o.value("actualPositionObject") != QJsonValue("0x6064") ||
                        !nullableNumber(o.value("countsPerMm"), true) ||
                        !nullableNumber(o.value("originCounts"), false) ||
                        !(o.value("inwardSign").isNull() || o.value("inwardSign") == QJsonValue(1) ||
                          o.value("inwardSign") == QJsonValue(-1)))
                        return fail("编码器位置源或单位换算不合法；未知项须为 null");
                    if (version2) {
                        if (!o.value("conversionVerified").isBool() || !o.value("applicationBindingVerified").isBool())
                            return fail("版本2轴须显式声明机械绑定与换算是否核验");
                        for (const auto &key:{"encoderCountsPerRev","gearRatio","travelMmPerRev"})
                            if (!nullableNumber(o.value(key),true)) return fail("编码器机械参数必须为正数或 null");
                        if (o.value("conversionVerified").toBool() && !hardware_config::axisConversionComplete(o))
                            return fail("编码器换算未完整不能标记核验");
                        if (o.value("applicationBindingVerified").toBool() && device.isNull())
                            return fail("机械侧别未绑定不能标记核验");
                    }
                    if (!device.isNull() && boundAxes.contains(device.toString()))
                        return fail("同一伺服不能绑定两个应用轴");
                    if (!device.isNull()) boundAxes.insert(device.toString());
                } else {
                    if ((!o.value("channelIndex").isNull() &&
                         !integer(o.value("channelIndex"), 0, 65535)) ||
                        !nullableNumber(o.value("scaleNPerCount"), false) ||
                        o.value("scaleNPerCount") == QJsonValue(0) ||
                        !nullableNumber(o.value("offsetCounts"), false) ||
                        o.value("unit") != QJsonValue("N"))
                        return fail("力通道编号或标定不合法");
                    const auto pdo = o.value("pdoEntry");
                    const auto type = o.value("rawType");
                    const QSet<QString> types{"int16", "uint16", "int32", "uint32", "float32", "float64"};
                    if ((!pdo.isNull() && !pdo.isObject()) ||
                        (!type.isNull() && (!type.isString() || !types.contains(type.toString()))))
                        return fail("力通道 PDO 必须是对象或 null，原始类型必须已知或 null");
                    if (pdo.isObject()) {
                        const auto entry = pdo.toObject();
                        const QRegularExpression hex("^0x[0-9a-fA-F]{4}$");
                        if (!entry.value("index").isString() ||
                            !hex.match(entry.value("index").toString()).hasMatch() ||
                            !integer(entry.value("subIndex"), 0, 255) ||
                            !integer(entry.value("bitLength"), 1, 64))
                            return fail("PDO 项须提供十六进制 index、subIndex 和 bitLength");
                    }
                    if (pdo.isObject() && !type.isNull()) {
                        const auto rawType=type.toString();
                        const int width=(rawType=="int16" || rawType=="uint16")?16:(rawType=="float64"?64:32);
                        if (pdo.toObject().value("bitLength").toInt()!=width)
                            return fail("PDO 位宽与原始数据类型不一致");
                    }
                    if (o.value("pdoVerified").toBool() &&
                        (pdo.isNull() || type.isNull() || o.value("channelIndex").isNull()))
                        return fail("力通道 PDO 核验需要实际通道、映射和原始类型");
                    if (version2) {
                        if (!o.value("wiringVerified").isBool()) return fail("力通道须显式声明物理接线是否核验");
                        if (!hardware_config::validateForceCalibration(o,error)) return false;
                        if (o.value("wiringVerified").toBool() &&
                            (device.isNull() || o.value("channelIndex").isNull()))
                            return fail("未绑定通道不得声明接线核验");
                    }
                    if (!device.isNull() && !o.value("channelIndex").isNull()) {
                        const auto channel = device.toString() + ":" + QString::number(o.value("channelIndex").toInt());
                        if (boundChannels.contains(channel)) return fail("同一模拟量通道重复绑定");
                        boundChannels.insert(channel);
                    }
                }
                // 配置核验标记不等于硬件采样有效位；本版本不提供实时采样。
                if (o.value("pdoVerified").toBool() &&
                    (device.isNull() || !verifiedDevices.contains(device.toString())))
                    return fail("未核验设备身份不能标记 PDO 已核验");
            }
        }
        output.document = root;
        error.clear();
        return true;
    }
};
#endif
