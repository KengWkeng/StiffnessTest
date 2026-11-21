#include "ConfiguredMotionPlanning.h"
#include <algorithm>

motion::PlanResult ConfiguredMotionPlanning::prepare(const HardwareInventory &inventory,
                                                    const QString &axisId, double start, double end)
{
    using namespace hardware_config;
    HardwareInventory checked;
    QString validationError;
    if (!HardwareInventory::parse(inventory.document, checked, validationError)) {
        motion::PlanResult invalid;
        invalid.result = motion::Result::err(motion::Status::InvalidArgument, "Invalid hardware inventory");
        return invalid;
    }
    auto fail=[](const char *s){motion::PlanResult r; r.result=motion::Result::err(motion::Status::InvalidArgument,s); return r;};
    if (inventory.document.value("schemaVersion").toInt()!=2)
        return fail("Offline planning requires schema 2 and verified application coordinates");
    QJsonObject axis;
    int index=0;
    for (const auto &a:inventory.document.value("axes").toArray()) {
        if (a.toObject().value("id")==QJsonValue(axisId)) {axis=a.toObject();break;} ++index;
    }
    if (axis.isEmpty() || axis.value("deviceId").isNull() ||
        axis.value("applicationBindingVerified")!=QJsonValue(true) || !axisConversionComplete(axis))
        return fail("Axis mechanical binding, counts/mm, sign or origin not verified");
    const auto p=axis.value("planning").toObject(); QString validation;
    if (!validatePlanning(p,validation) || p.value("limitsVerified")!=QJsonValue(true))
        return fail("Explicit verified mechanical position boundaries required");
    for (const auto &k:{"vmax","amax","positionMin","positionMax"})
        if (!finiteNumber(p.value(k))) return fail("Planning limits incomplete");
    const bool sc=p.value("kind")==QJsonValue("s_curve");
    if (p.value("kind")!=QJsonValue("trapezoid") && !sc) return fail("Planner kind unknown");
    if (sc && !finiteNumber(p.value("jmax"))) return fail("S curve requires positive finite jmax");
    if (!std::isfinite(start) || !std::isfinite(end)) return fail("Nonfinite boundary");
    const auto unit=p.value("coordinateUnit").toString();
    if (unit!="mm" && unit!="encoder_count") return fail("Unknown planning coordinate unit");
    const double factor=unit=="mm" ? 0.001 : 0.001/axis.value("countsPerMm").toDouble();
    auto position=[&](double q){return unit=="mm" ? q*factor :
        (q-axis.value("originCounts").toDouble())*factor*axis.value("inwardSign").toDouble();};
    motion::PlanRequest request;
    request.kind=sc ? motion::PlannerKind::SCurve : motion::PlannerKind::Trapezoid;
    request.axis.value=static_cast<std::uint16_t>(index);
    request.start.q=motion::Metres{position(start)}; request.end.q=motion::Metres{position(end)};
    request.limits.vmax=motion::MetresPerSecond{p.value("vmax").toDouble()*factor};
    request.limits.amax=motion::MetresPerSecond2{p.value("amax").toDouble()*factor};
    request.limits.jmax=motion::MetresPerSecond3{sc ? p.value("jmax").toDouble()*factor : 0};
    const double lo=position(p.value("positionMin").toDouble()), hi=position(p.value("positionMax").toDouble());
    request.limits.qMin=motion::Metres{std::min(lo,hi)}; request.limits.qMax=motion::Metres{std::max(lo,hi)};
    return motion::prepareTrajectory(request); // never creates a runtime, client, command or lease
}


motion::PlanResult ConfiguredMotionPlanning::prepareMillimetres(const HardwareInventory &inventory,
                                                               const QString &axisId,
                                                               double startMm, double targetMm)
{
    for (const auto &value : inventory.document.value("axes").toArray()) {
        const auto axis = value.toObject();
        if (axis.value("id").toString() != axisId)
            continue;
        const auto unit = axis.value("planning").toObject().value("coordinateUnit").toString();
        if (unit == "mm")
            return prepare(inventory, axisId, startMm, targetMm);
        if (unit == "encoder_count" && hardware_config::axisConversionComplete(axis)) {
            const double scale = axis.value("countsPerMm").toDouble() * axis.value("inwardSign").toDouble();
            const double origin = axis.value("originCounts").toDouble();
            return prepare(inventory, axisId, startMm * scale + origin, targetMm * scale + origin);
        }
        break;
    }
    motion::PlanResult result;
    result.result = motion::Result::err(motion::Status::InvalidArgument,
                                        "Application coordinates or verified encoder conversion missing");
    return result;
}
