#pragma once
#include <QJsonObject>
#include <QString>
#include <cmath>

namespace hardware_config {
inline bool validatePlanning(const QJsonValue &value, QString &error) {
    if (value.isUndefined() || value.isNull()) return true; // v1/v2 backwards compatible; not ready
    auto fail=[&](const QString &s){error=s; return false;};
    if (!value.isObject()) return fail("planning 必须是对象或 null");
    const auto p=value.toObject();
    for (const auto &k:{"vmax","amax","jmax","positionMin","positionMax"}) {
        const auto v=p.value(k);
        if (!v.isNull() && (!v.isDouble() || !std::isfinite(v.toDouble()) ||
            ((QString(k)=="vmax" || QString(k)=="amax" || QString(k)=="jmax") && v.toDouble()<=0)))
            return fail("planning 数值必须为有限值；v/a/j 必须为正；未知须显式 null");
    }
    if (!(p.value("kind").isNull() || p.value("kind")==QJsonValue("trapezoid") || p.value("kind")==QJsonValue("s_curve")) ||
        !(p.value("coordinateUnit").isNull() || p.value("coordinateUnit")==QJsonValue("mm") || p.value("coordinateUnit")==QJsonValue("encoder_count")) ||
        !p.value("limitsVerified").isBool()) return fail("planning 类型/单位/限位核验标记非法");
    if (p.value("positionMin").isDouble() && p.value("positionMax").isDouble() &&
        p.value("positionMin").toDouble()>=p.value("positionMax").toDouble()) return fail("planning 机械位置边界必须递增");
    // Partial configurations may be saved, but ConfiguredMotionPlanning::prepare rejects missing data.
    return true;
}
}
