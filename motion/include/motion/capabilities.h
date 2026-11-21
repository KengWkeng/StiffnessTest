#ifndef MOTION_CAPABILITIES_H
#define MOTION_CAPABILITIES_H

// 驱动能力与 Profile 边界。标准 CiA402 不意味着即插即用。
// 不绑定力川或任何具体厂商产品码；具体 ESI / 固件校验留待首个驱动型号确认后填写。

#include "motion/types.h"

#include <cstdint>

namespace motion {

struct DriveCapabilities {
    bool csp = false;
    bool csv = false;
    bool cst = false;
    bool pp = false;
    bool homing = false;
    bool hasPositionActual = false;      // 0x6064 一类
    bool hasVelocityActual = false;      // 0x606C；有此位仍须确认单位与滤波语义
    bool hasFollowingError = false;
    bool dcSupported = false;
    bool quickStopSupported = false;
    bool watchdogSupported = false;
    bool optionalVelocityFfMappable = false;
    bool optionalTorqueFfMappable = false;
};

// 进入可运行状态前，所选模式的全部必需项必须为真。
inline bool requiredForMode(const DriveCapabilities &c, Cia402Mode mode)
{
    if (!c.hasPositionActual)
        return false;
    switch (mode) {
    case Cia402Mode::Csp:
        return c.csp;
    case Cia402Mode::Csv:
        return c.csv;
    case Cia402Mode::Cst:
        return c.cst;
    case Cia402Mode::Pp:
        return c.pp;
    case Cia402Mode::Homing:
        return c.homing;
    case Cia402Mode::None:
        return false;
    }
    return false;
}

struct DriveIdentity {
    std::uint32_t vendorId = 0;
    std::uint32_t productCode = 0;
    std::uint32_t revision = 0;
    // 名称仅作诊断，不得作为运行分支条件。
    const char *name = nullptr;
};

struct DriveProfile {
    DriveIdentity identity;
    DriveCapabilities capabilities;
    std::uint8_t positionPdoBits = 32;
    bool positionSigned = true;
    DurationNs minCycle;
    DurationNs maxCycle;
    // 下列停止参数必须按负载与机构确认后写入，此处不填未验证数值。
    bool quickStopDecelerationConfigured = false;
    bool watchdogConfigured = false;
};

enum class KinematicKind : std::uint8_t {
    LinearScrew = 0,
    RotaryDirect = 1
};

// 机构映射：计数 <-> 物理量。换机构改这里，不改厂商 Profile。
struct Kinematics {
    KinematicKind kind = KinematicKind::LinearScrew;
    MotionDimension dimension = MotionDimension::Linear;
    double countsPerMetre = 0.0;   // 线性；必须由标定提供，0 表示未配置
    double countsPerRadian = 0.0;  // 旋转
    double direction = 1.0;        // +1 或 -1；刚度应用中向内为正在轴组坐标策略里再定义
    Metres zeroOffset;             // 应用零点
};

inline bool kinematicsConfigured(const Kinematics &k)
{
    if (k.dimension == MotionDimension::Linear)
        return k.countsPerMetre != 0.0 && (k.direction == 1.0 || k.direction == -1.0);
    return k.countsPerRadian != 0.0 && (k.direction == 1.0 || k.direction == -1.0);
}

// 将物理位置转为计数。未配置时返回 false，不默默使用 1:1。
inline bool metresToCounts(const Kinematics &k, Metres q, std::int32_t *counts)
{
    if (!counts || !kinematicsConfigured(k) || k.dimension != MotionDimension::Linear)
        return false;
    const double raw = (q.v - k.zeroOffset.v) * k.direction * k.countsPerMetre;
    if (raw >= 2147483647.0 || raw <= -2147483648.0)
        return false;
    *counts = static_cast<std::int32_t>(raw >= 0.0 ? raw + 0.5 : raw - 0.5);
    return true;
}

inline bool countsToMetres(const Kinematics &k, std::int32_t counts, Metres *q)
{
    if (!q || !kinematicsConfigured(k) || k.dimension != MotionDimension::Linear)
        return false;
    q->v = k.zeroOffset.v + (static_cast<double>(counts) / k.countsPerMetre) * k.direction;
    return true;
}

}  // namespace motion

#endif  // MOTION_CAPABILITIES_H
