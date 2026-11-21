#ifndef MOTION_TYPES_H
#define MOTION_TYPES_H

// 运动核心的标识、容量与时间类型。
// 周期、轴数与容量是编译期上限，不构成已测实时性能或 1 ms 周期承诺。

#include "motion/units.h"

#include <cstdint>
#include <cstddef>

namespace motion {

inline constexpr std::size_t kMaxAxes = 8;
inline constexpr std::size_t kMaxAxisGroups = 4;
inline constexpr std::size_t kMaxCommandsPerCycle = 8;
inline constexpr std::size_t kCommandTableCapacity = 32;
inline constexpr std::size_t kEventQueueCapacity = 64;
inline constexpr int kSeqLockMaxRetries = 4;  // 读失败后按数据年龄作废，不得无界重试

// 运行时钟域的单调时间，单位纳秒。不得用墙钟生成未经转换的命令有效期。
struct TimeNs {
    std::int64_t ns = 0;
    static TimeNs from_ns(std::int64_t v) { return TimeNs{v}; }
};

struct DurationNs {
    std::int64_t ns = 0;
    static DurationNs from_ns(std::int64_t v) { return DurationNs{v}; }
    static DurationNs from_ms(std::int64_t ms) { return DurationNs{ms * 1000000}; }
    double seconds() const { return static_cast<double>(ns) * 1.0e-9; }
};

inline TimeNs operator+(TimeNs t, DurationNs d) { return TimeNs{t.ns + d.ns}; }
inline DurationNs operator-(TimeNs a, TimeNs b) { return DurationNs{a.ns - b.ns}; }
inline bool operator<(TimeNs a, TimeNs b) { return a.ns < b.ns; }
inline bool operator<=(TimeNs a, TimeNs b) { return a.ns <= b.ns; }
inline bool operator==(TimeNs a, TimeNs b) { return a.ns == b.ns; }
inline bool operator<(DurationNs a, DurationNs b) { return a.ns < b.ns; }
inline bool operator==(DurationNs a, DurationNs b) { return a.ns == b.ns; }

struct CycleId {
    std::uint64_t value = 0;
    CycleId next() const { return CycleId{value + 1}; }
};

inline bool operator==(CycleId a, CycleId b) { return a.value == b.value; }
inline bool operator<(CycleId a, CycleId b) { return a.value < b.value; }
inline bool operator<=(CycleId a, CycleId b) { return a.value <= b.value; }

struct CommandId { std::uint64_t value = 0; };
inline bool operator==(CommandId a, CommandId b) { return a.value == b.value; }

struct Generation { std::uint32_t value = 0; };
inline bool operator==(Generation a, Generation b) { return a.value == b.value; }

struct LeaseId { std::uint64_t value = 0; };
inline bool operator==(LeaseId a, LeaseId b) { return a.value == b.value; }

struct SessionEpoch { std::uint64_t value = 0; };
inline bool operator==(SessionEpoch a, SessionEpoch b) { return a.value == b.value; }

struct ConfigGeneration { std::uint32_t value = 0; };
inline bool operator==(ConfigGeneration a, ConfigGeneration b) { return a.value == b.value; }

struct AxisId { std::uint8_t value = 0; };
inline bool operator==(AxisId a, AxisId b) { return a.value == b.value; }

struct AxisGroupId { std::uint8_t value = 0; };
inline bool operator==(AxisGroupId a, AxisGroupId b) { return a.value == b.value; }

enum class MotionDimension : std::uint8_t {
    Linear = 0,
    Rotary = 1
};

enum class Cia402Mode : std::uint8_t {
    None = 0,
    Csp = 8,   // 周期同步位置。刚度应用全程使用此模式。
    Csv = 9,   // 独立契约，首版不实现执行器。
    Cst = 10,  // 独立契约，首版不实现执行器。
    Pp = 1,
    Homing = 6
};

enum class StopPolicy : std::uint8_t {
    ControlledDecel = 0,  // 按已选减速度受控停止（软件策略）
    QuickStop = 1,        // 请求驱动 Quick Stop（仍非硬件 STO）
    DisableVoltage = 2,   // 断使能；不是普适安全停机
    Hold = 3
};

// 软件停止、Quick Stop、CSP 受控停止、断使能不能等同于硬件急停或 STO。
inline constexpr const char kSoftwareStopIsNotSto[] =
    "software stop is not hardware STO or E-stop";

}  // namespace motion

#endif  // MOTION_TYPES_H
