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
    double raw = 0.0;
    double x = 0.0;
    double y = 0.0;
    bool finite = false;
};

inline bool coef_finite(const CubicCoef& k)
{
    return std::isfinite(k.scale) && std::isfinite(k.a) && std::isfinite(k.b)
        && std::isfinite(k.c) && std::isfinite(k.d);
}

/* x = raw * scale；y = ((a*x+b)*x+c)*x+d。溢出或非有限数记为无效，不改成 0。 */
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

#endif
