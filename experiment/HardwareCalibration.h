#ifndef HARDWARECALIBRATION_H
#define HARDWARECALIBRATION_H
#include <QJsonObject>
#include <QString>
#include <cmath>
#include <limits>

namespace hardware_config {
inline bool finiteNumber(const QJsonValue &v) {
    return v.isDouble() && std::isfinite(v.toDouble());
}
inline bool orderedRange(const QJsonObject &o, const char *lo, const char *hi) {
    return finiteNumber(o.value(lo)) && finiteNumber(o.value(hi)) &&
           o.value(lo).toDouble() < o.value(hi).toDouble();
}
inline bool forceCalibrationComplete(const QJsonObject &signal) {
    const auto c=signal.value("calibration").toObject();
    const auto e=c.value("rawToElectrical").toObject();
    const auto f=c.value("electricalToForce").toObject();
    return c.value("verified")==QJsonValue(true) &&
        (e.value("unit")==QJsonValue("V") || e.value("unit")==QJsonValue("mA")) &&
        finiteNumber(e.value("scale")) && e.value("scale").toDouble()!=0 &&
        finiteNumber(e.value("offset")) && orderedRange(e,"rawMin","rawMax") &&
        finiteNumber(f.value("gainNPerUnit")) && f.value("gainNPerUnit").toDouble()!=0 &&
        finiteNumber(f.value("zeroElectrical")) && orderedRange(f,"electricalMin","electricalMax");
}
// 仅校验配置，不把未填完整的标定当作错误许可。verified=true 时则必须完整。
inline bool validateForceCalibration(const QJsonObject &signal, QString &error) {
    auto fail=[&](const char *s){error=QString::fromUtf8(s);return false;};
    if (!signal.value("calibration").isObject()) return fail("缺少分段力标定对象");
    const auto c=signal.value("calibration").toObject();
    if (!c.value("verified").isBool() || !c.value("rawToElectrical").isObject() ||
        !c.value("electricalToForce").isObject()) return fail("分段力标定结构不完整");
    const auto e=c.value("rawToElectrical").toObject();
    const auto f=c.value("electricalToForce").toObject();
    const auto unit=e.value("unit");
    if (!(unit.isNull() || unit==QJsonValue("V") || unit==QJsonValue("mA")))
        return fail("电气量单位只能是已核验 V、mA 或未配置 null");
    for (const auto &key:{"scale","offset","rawMin","rawMax"})
        if (!e.value(key).isNull() && !finiteNumber(e.value(key))) return fail("原始量到电气量参数必须有限或显式 null");
    for (const auto &key:{"gainNPerUnit","zeroElectrical","electricalMin","electricalMax"})
        if (!f.value(key).isNull() && !finiteNumber(f.value(key))) return fail("电气量到力参数必须有限或显式 null");
    if (e.value("scale")==QJsonValue(0) || f.value("gainNPerUnit")==QJsonValue(0))
        return fail("标定增益不能为零");
    if (finiteNumber(e.value("rawMin")) && finiteNumber(e.value("rawMax")) && !orderedRange(e,"rawMin","rawMax"))
        return fail("原始量范围无效");
    if (finiteNumber(f.value("electricalMin")) && finiteNumber(f.value("electricalMax")) && !orderedRange(f,"electricalMin","electricalMax"))
        return fail("电气量范围无效");
    if (!signal.value("scaleNPerCount").isNull() || !signal.value("offsetCounts").isNull())
        return fail("版本2只使用分段标定，不与版本1直达牛顿系数混用");
    if (c.value("verified").toBool() && !forceCalibrationComplete(signal)) return fail("已核验力标定仍有未配置参数");
    return true;
}
inline bool axisConversionComplete(const QJsonObject &axis) {
    return axis.value("conversionVerified")==QJsonValue(true) &&
        finiteNumber(axis.value("countsPerMm")) && axis.value("countsPerMm").toDouble()>0 &&
        finiteNumber(axis.value("originCounts")) &&
        (axis.value("inwardSign")==QJsonValue(1) || axis.value("inwardSign")==QJsonValue(-1));
}
// 只做非实时数值换算；sampleValid 必须来自实际采样质量，不得用历史观测置真。
// 失败始终清空输出，防止再次使用上一条有效物理值。
inline bool forceFromRaw(const QJsonObject &signal, double raw, bool sampleValid,
                         double &electrical, double &newtons) {
    electrical=newtons=std::numeric_limits<double>::quiet_NaN();
    if (!sampleValid || !std::isfinite(raw) || signal.value("enabled")!=QJsonValue(true) ||
        signal.value("wiringVerified")!=QJsonValue(true) || signal.value("pdoVerified")!=QJsonValue(true) ||
        signal.value("deviceId").toString().isEmpty() || !forceCalibrationComplete(signal)) return false;
    const auto c=signal.value("calibration").toObject();
    const auto e=c.value("rawToElectrical").toObject();
    const auto f=c.value("electricalToForce").toObject();
    if (raw<e.value("rawMin").toDouble() || raw>e.value("rawMax").toDouble()) return false;
    const double value=raw*e.value("scale").toDouble()+e.value("offset").toDouble();
    if (!std::isfinite(value) || value<f.value("electricalMin").toDouble() ||
        value>f.value("electricalMax").toDouble()) return false;
    const double force=(value-f.value("zeroElectrical").toDouble())*f.value("gainNPerUnit").toDouble();
    if (!std::isfinite(force)) return false;
    electrical=value; newtons=force; return true;
}
inline bool positionFromCounts(const QJsonObject &axis, qint32 counts, bool sampleValid, double &mm) {
    mm=std::numeric_limits<double>::quiet_NaN();
    if (!sampleValid || axis.value("enabled")!=QJsonValue(true) ||
        axis.value("applicationBindingVerified")!=QJsonValue(true) || axis.value("pdoVerified")!=QJsonValue(true) ||
        axis.value("deviceId").toString().isEmpty() || !axisConversionComplete(axis)) return false;
    const double p=(static_cast<double>(counts)-axis.value("originCounts").toDouble()) /
        axis.value("countsPerMm").toDouble()*axis.value("inwardSign").toDouble();
    if (!std::isfinite(p)) return false;
    mm=p; return true;
}
}
#endif
