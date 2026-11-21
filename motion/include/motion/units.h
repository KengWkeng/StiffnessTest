#ifndef MOTION_UNITS_H
#define MOTION_UNITS_H

// 带单位的物理量。运动核心禁止用不标明 m / rad 的通用 double 接口传递位置或速度。
// 计数、电子齿轮、丝杠导程、减速比及方向只在映射层（Kinematics）转换。

#include <cmath>
#include <cstdint>

namespace motion {

struct Metres {
    double v = 0.0;
    static Metres from_m(double x) { return Metres{x}; }
    static Metres from_mm(double mm) { return Metres{mm * 1.0e-3}; }
    double mm() const { return v * 1.0e3; }
};

struct MetresPerSecond {
    double v = 0.0;
    static MetresPerSecond from_m_s(double x) { return MetresPerSecond{x}; }
    static MetresPerSecond from_mm_s(double mm_s) { return MetresPerSecond{mm_s * 1.0e-3}; }
    double mm_s() const { return v * 1.0e3; }
};

struct MetresPerSecond2 {
    double v = 0.0;
    static MetresPerSecond2 from_m_s2(double x) { return MetresPerSecond2{x}; }
    static MetresPerSecond2 from_mm_s2(double mm_s2) { return MetresPerSecond2{mm_s2 * 1.0e-3}; }
    double mm_s2() const { return v * 1.0e3; }
};

// 加加速度。S 型规划器声明为分段恒定 jerk（加速度分段线性）。
struct MetresPerSecond3 {
    double v = 0.0;
    static MetresPerSecond3 from_m_s3(double x) { return MetresPerSecond3{x}; }
    static MetresPerSecond3 from_mm_s3(double mm_s3) { return MetresPerSecond3{mm_s3 * 1.0e-3}; }
};

struct Radians {
    double v = 0.0;
    static Radians from_rad(double x) { return Radians{x}; }
};

struct RadiansPerSecond {
    double v = 0.0;
    static RadiansPerSecond from_rad_s(double x) { return RadiansPerSecond{x}; }
};

struct RadiansPerSecond2 {
    double v = 0.0;
    static RadiansPerSecond2 from_rad_s2(double x) { return RadiansPerSecond2{x}; }
};

// 电机转矩，不等于试样力。
struct NewtonMetres {
    double v = 0.0;
    static NewtonMetres from_nm(double x) { return NewtonMetres{x}; }
};

// 力（应用层 / 传感器）。不能未经机构确认把两侧力求和当作试样载荷。
struct Newtons {
    double v = 0.0;
    static Newtons from_n(double x) { return Newtons{x}; }
};

inline Metres operator+(Metres a, Metres b) { return Metres{a.v + b.v}; }
inline Metres operator-(Metres a, Metres b) { return Metres{a.v - b.v}; }
inline Metres operator-(Metres a) { return Metres{-a.v}; }
inline Metres operator*(Metres a, double s) { return Metres{a.v * s}; }
inline Metres operator*(double s, Metres a) { return Metres{a.v * s}; }
inline bool almostEqual(double a, double b, double eps)
{
    return std::fabs(a - b) <= eps;
}

}  // namespace motion

#endif  // MOTION_UNITS_H
