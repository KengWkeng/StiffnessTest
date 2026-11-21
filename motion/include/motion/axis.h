#ifndef MOTION_AXIS_H
#define MOTION_AXIS_H

// 轴反馈与模拟轴。真实 CiA402 编解码依赖 IgH/PDO，本核心用接口隔离，不在此链接 IgH。

#include "motion/capabilities.h"
#include "motion/cycle.h"
#include "motion/reference.h"
#include "motion/result.h"

namespace motion {

enum class VelocitySource : std::uint8_t {
    None = 0,
    DriveObject,     // 如 0x606C，须另确认单位
    PositionDifference  // 仅用两个有效同源位置及对应时间间隔
};

struct AxisFeedback {
    AxisId axis;
    Metres q;
    MetresPerSecond v;
    VelocitySource velocitySource = VelocitySource::None;
    std::uint64_t seq = 0;
    TimeNs sampleTime;
    DurationNs age;
    bool positionValid = false;
    bool velocityValid = false;
    bool busValid = false;       // WC / 在线，不能用新鲜度替代
    bool operational = false;
    bool enabled402 = false;
    std::uint16_t statusWord = 0;
    std::int16_t errorCode = 0;
    Metres followingError;
    bool followingErrorValid = false;
};

struct AxisCommandState {
    AxisId axis;
    Metres qCmd;
    MetresPerSecond vCmd;
    MetresPerSecond2 aCmd;
    bool valid = false;
};

class IAxis {
public:
    virtual ~IAxis() = default;
    virtual AxisId id() const noexcept = 0;
    virtual const DriveProfile &profile() const noexcept = 0;
    virtual const Kinematics &kinematics() const noexcept = 0;
    virtual AxisFeedback feedback() const noexcept = 0;
    virtual AxisCommandState commandState() const noexcept = 0;
    virtual Result applyPositionCommand(const CycleContext &cycle,
                                        Metres qCmd,
                                        MetresPerSecond vCmd,
                                        MetresPerSecond2 aCmd) noexcept = 0;
    virtual void latchFault(const char *reason) noexcept = 0;
};

// 无硬件模拟轴：把命令位置量化为计数，再反算反馈。供确定性测试，不代表驱动行为。
class SimulatedAxis final : public IAxis {
public:
    SimulatedAxis(AxisId id, DriveProfile profile, Kinematics kin) noexcept;

    AxisId id() const noexcept override { return m_id; }
    const DriveProfile &profile() const noexcept override { return m_profile; }
    const Kinematics &kinematics() const noexcept override { return m_kin; }
    AxisFeedback feedback() const noexcept override { return m_fb; }
    AxisCommandState commandState() const noexcept override { return m_cmd; }

    Result applyPositionCommand(const CycleContext &cycle,
                                Metres qCmd,
                                MetresPerSecond vCmd,
                                MetresPerSecond2 aCmd) noexcept override;
    void latchFault(const char *reason) noexcept override;

    void setOperational(bool on) noexcept;
    std::int32_t lastCounts() const noexcept { return m_counts; }
    const char *faultReason() const noexcept { return m_fault; }

private:
    AxisId m_id;
    DriveProfile m_profile;
    Kinematics m_kin;
    AxisFeedback m_fb{};
    AxisCommandState m_cmd{};
    std::int32_t m_counts = 0;
    bool m_havePrev = false;
    Metres m_prevQ{};
    TimeNs m_prevTime{};
    const char *m_fault = nullptr;
};

}  // namespace motion

#endif  // MOTION_AXIS_H
