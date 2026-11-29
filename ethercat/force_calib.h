#ifndef STIFFNESS_FORCE_CALIB_H
#define STIFFNESS_FORCE_CALIB_H

#include <cmath>
#include <cstdint>

struct CubicCoef {
    double scale = 1.0;
    double a = 0.0;
    double b = 0.0;
    double c = 1.0;
    double d = 0.0;
};

struct ForceTriple {
    double raw = 0.0; /* 电流 mA，界面「原始」 */
    double x = 0.0;   /* 0–20000 分度 */
    double y = 0.0;   /* N：立方校正作用在 kg 上后再 ×9.8 */
    bool finite = false;
};

/* EC3A-AE0830 手册：电流模式 0–20 mA 对应模拟量 0–20000，分辨率 0.001 mA。
   PDO 读 0x6000:09 / 0x0A（VmACh0/1，REAL32，单位为 mA）。
   若 |vma| 大于启发式上限，则按已是分度处理（不把 ~10 mA 误判成分度）。
   力传感器：10 mA 为中性（0 kg / 0 N），20 mA 为满量程 500 kg = 4900 N，
   0 mA 为 −500 kg = −4900 N。y = kg × 9.8。 */
constexpr double kForceAdcFullMa = 20.0;
constexpr double kForceAdcFullDiv = 20000.0;
constexpr double kForceNeutralMa = 10.0;
constexpr double kForceFullScaleKg = 500.0;
constexpr double kForceG = 9.8;
constexpr double kForceMaHeuristicMax = 25.0;

inline double force_vma_to_div(double vma) noexcept
{
    if (!std::isfinite(vma)) return vma;
    if (std::fabs(vma) <= kForceMaHeuristicMax)
        return vma * (kForceAdcFullDiv / kForceAdcFullMa);
    return vma;
}

inline double force_div_to_ma(double div) noexcept
{
    return div * (kForceAdcFullMa / kForceAdcFullDiv);
}

inline double force_ma_to_kg(double ma) noexcept
{
    return (ma - kForceNeutralMa) / (kForceAdcFullMa - kForceNeutralMa) * kForceFullScaleKg;
}

inline double force_kg_to_n(double kg) noexcept
{
    return kg * kForceG;
}

inline bool coef_finite(const CubicCoef& k)
{
    return std::isfinite(k.scale) && std::isfinite(k.a) && std::isfinite(k.b)
        && std::isfinite(k.c) && std::isfinite(k.d);
}

/* x = raw * scale；y = ((a*x+b)*x+c)*x+d。溢出或非有限数记为无效，不改成 0。
   旧 INT16 路径保持原语义，不做 kg→N，供既有测试使用。 */
inline ForceTriple force_chain(int16_t raw, const CubicCoef& k)
{
    ForceTriple r;
    r.raw = (double)raw;
    if (!coef_finite(k)) return r;
    r.x = r.raw * k.scale;
    if (!std::isfinite(r.x)) return r;
    double y = ((k.a * r.x + k.b) * r.x + k.c) * r.x + k.d;
    if (!std::isfinite(y)) return r;
    r.y = y;
    r.finite = true;
    return r;
}

/* vma：0x6000 VmACh REAL32（mA，偶为分度）。raw=mA，x=分度；
   配置里的三次多项式作用在 kg 上（现配置为单位映射），再 ×9.8 得到 y（N）。 */
inline ForceTriple force_from_vma(double vma, const CubicCoef& k)
{
    ForceTriple r;
    if (!std::isfinite(vma)) return r;
    const double div = force_vma_to_div(vma);
    if (!std::isfinite(div)) return r;
    const double ma = force_div_to_ma(div);
    r.raw = ma;
    r.x = div;
    if (!coef_finite(k)) return r;
    double kg = force_ma_to_kg(ma);
    if (!std::isfinite(kg)) return r;
    double x = kg * k.scale;
    if (!std::isfinite(x)) return r;
    double y_kg = ((k.a * x + k.b) * x + k.c) * x + k.d;
    if (!std::isfinite(y_kg)) return r;
    r.y = force_kg_to_n(y_kg);
    r.finite = true;
    return r;
}

#endif
