#ifndef HARDWAREREADINESS_H
#define HARDWAREREADINESS_H
#include "HardwareInventory.h"
#include <QHash>
#include <QStringList>

// 该快照只能由未来的真实运行时提供，绝不能从 JSON 的 observation 自动构造。
struct HardwareDeviceSnapshot {
    bool online = false;
    bool identityMatched = false;
    bool workingCounterValid = false;
};
struct HardwareFeedbackSnapshot {
    bool valid = false;
    qint64 receiveTimeNs = -1; // 与 nowNs 同一单调时钟
    quint64 sequence = 0;
    bool sequenceAdvancing = false;
};
struct HardwareRuntimeSnapshot {
    bool attached = false;
    bool scanComplete = false;
    qint64 nowNs = -1;
    qint64 maximumAgeNs = 0; // 必须由已确认的应用策略提供，不假设 1 ms。
    QHash<QString,HardwareDeviceSnapshot> devices;
    QHash<QString,HardwareFeedbackSnapshot> axisSamples;
    QHash<QString,HardwareFeedbackSnapshot> forceSamples;
};
enum class HardwareDeviceState { Disabled, Missing, Unverified, Online };
inline HardwareDeviceState hardwareDeviceState(const QJsonObject &device, const HardwareRuntimeSnapshot &runtime) {
    if (device.value("enabled")!=QJsonValue(true)) return HardwareDeviceState::Disabled;
    if (!runtime.attached) return HardwareDeviceState::Unverified;
    const auto id=device.value("id").toString();
    if (!runtime.devices.contains(id))
        return runtime.scanComplete ? HardwareDeviceState::Missing : HardwareDeviceState::Unverified;
    const auto state=runtime.devices.value(id);
    if (!state.online) return HardwareDeviceState::Missing;
    return state.identityMatched ? HardwareDeviceState::Online : HardwareDeviceState::Unverified;
}
struct HardwareReadiness {
    bool inventoryReadable = false;
    bool dualAxisConfigurationReady = false;
    bool dualAxisMeasurementReady = false;
    bool motionReady = false; // 本版本始终为 false，不创建或使能运动执行器。
    QStringList configurationBlockers;
    QStringList measurementBlockers;
    QStringList motionBlockers;
};
inline HardwareReadiness assessHardwareReadiness(const HardwareInventory &inventory,
                                                const HardwareRuntimeSnapshot &runtime = {}) {
    HardwareReadiness result;
    const auto root=inventory.document;
    QString parseError; HardwareInventory checked;
    if (!HardwareInventory::parse(root,checked,parseError)) {
        result.configurationBlockers << "设备清单未通过结构校验: "+parseError;
        result.measurementBlockers=result.configurationBlockers;
        result.motionBlockers=result.configurationBlockers;
        return result;
    }
    result.inventoryReadable=true;
    if (root.value("schemaVersion").toInt()!=2)
        result.configurationBlockers << "双轴就绪评估需版本2的显式状态与分段标定";
    QHash<QString,QJsonObject> devices;
    for(const auto &v:root.value("ethercat").toObject().value("devices").toArray()) {
        auto o=v.toObject(); devices.insert(o.value("id").toString(),o);
    }
    auto checkDevice=[&](const QString &deviceId,const QString &name) {
        if (!devices.contains(deviceId)) { result.configurationBlockers<<name+": 未绑定设备"; return; }
        const auto d=devices.value(deviceId);
        if (d.value("enabled")!=QJsonValue(true)) result.configurationBlockers<<name+": 设备禁用";
        if (d.value("expectedPresent")!=QJsonValue(true)) result.configurationBlockers<<name+": 设备为待接占位";
        if (d.value("identityVerified")!=QJsonValue(true)) result.configurationBlockers<<name+": 身份未核验";
    };
    for(const auto &section:{"axes","forceInputs"}) {
        const bool axis=QString(section)=="axes";
        QHash<QString,QJsonObject> feedbackMappings;
        for(const auto &v:root.value(section).toArray()) {
            const auto o=v.toObject(); feedbackMappings.insert(o.value("id").toString(),o);
        }
        const QStringList required=axis ? QStringList{"axis_left","axis_right"} : QStringList{"force_left","force_right"};
        for(const auto &name:required) {
            if (!feedbackMappings.contains(name)) { result.configurationBlockers<<name+": 缺少逻辑信号"; continue; }
            const auto signal=feedbackMappings.value(name);
            if (signal.value("enabled")!=QJsonValue(true)) result.configurationBlockers<<name+": 信号禁用";
            if (signal.value("pdoVerified")!=QJsonValue(true)) result.configurationBlockers<<name+": PDO 未核验";
            checkDevice(signal.value("deviceId").toString(),name);
            if (axis) {
                if (signal.value("applicationBindingVerified")!=QJsonValue(true))
                    result.configurationBlockers<<name+": 机械左右侧别未核验";
                if (!hardware_config::axisConversionComplete(signal))
                    result.configurationBlockers<<name+": 编码器毫米换算/方向/零点未核验";
            } else {
                if (signal.value("wiringVerified")!=QJsonValue(true))
                    result.configurationBlockers<<name+": 物理力通道接线未核验";
                if (signal.value("channelIndex").isNull() || signal.value("pdoEntry").isNull() || signal.value("rawType").isNull())
                    result.configurationBlockers<<name+": 模拟量通道/映射/类型未配置";
                if (!hardware_config::forceCalibrationComplete(signal))
                    result.configurationBlockers<<name+": 原始量/电气量/牛顿标定未核验";
            }
        }
        for(const auto &name:required) {
            if (!feedbackMappings.contains(name)) continue;
            const auto signal=feedbackMappings.value(name);
            const auto deviceId=signal.value("deviceId").toString();
            if (!devices.contains(deviceId) || hardwareDeviceState(devices.value(deviceId),runtime)!=HardwareDeviceState::Online)
                result.measurementBlockers<<name+": 缺少身份匹配的实时在线设备";
            else if (!runtime.devices.value(deviceId).workingCounterValid)
                result.measurementBlockers<<name+": 工作计数无效";
            const auto &samples=axis?runtime.axisSamples:runtime.forceSamples;
            if (!samples.contains(name)) result.measurementBlockers<<name+": 没有实时样本";
            else {
                const auto sample=samples.value(name);
                if (!sample.valid || !sample.sequenceAdvancing)
                    result.measurementBlockers<<name+": 样本无效或序号未更新";
                if (runtime.nowNs<0 || runtime.maximumAgeNs<=0 || sample.receiveTimeNs<0 ||
                    sample.receiveTimeNs>runtime.nowNs || runtime.nowNs-sample.receiveTimeNs>runtime.maximumAgeNs)
                    result.measurementBlockers<<name+": 样本超龄或新鲜度策略未配置";
            }
        }
    }
    result.dualAxisConfigurationReady=result.configurationBlockers.isEmpty();
    result.measurementBlockers.append(result.configurationBlockers);
    if (!runtime.attached) result.measurementBlockers << "真实 EtherCAT 采样运行时未接入";
    if (!runtime.scanComplete) result.measurementBlockers << "缺少完整实时枚举结果";
    result.dualAxisMeasurementReady=result.measurementBlockers.isEmpty();
    result.motionBlockers=result.measurementBlockers;
    result.motionBlockers << "诊断只读模式禁止运动" << "本版本未实现真实运动运行时及其机械限位/互锁验证";
    return result;
}
#endif
