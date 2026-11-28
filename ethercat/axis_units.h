#ifndef STIFFNESS_AXIS_UNITS_H
#define STIFFNESS_AXIS_UNITS_H

#include <cmath>
#include <cstdint>

/* 输入框数值 <-> 相对编码器计数（尚未乘方向、尚未加零点）的换算。
   multiply: counts = user * factor
   divide:   counts = user / factor
   再在映射层做 target = zero + round(s) * direction。 */

enum class InputScaleOp : uint8_t {
    Multiply = 0,
    Divide = 1
};

inline int displacement_display_decimals() noexcept { return 4; } /* 手册：100 nm/count = 0.0001 mm */
inline int force_calib_display_decimals() noexcept { return 3; }
inline int force_raw_display_decimals() noexcept { return 0; }

inline bool user_to_rel_counts(InputScaleOp op, double factor, double user, int32_t& out) noexcept
{
    if (!std::isfinite(user) || !std::isfinite(factor) || !(factor > 0)) return false;
    double s = (op == InputScaleOp::Divide) ? (user / factor) : (user * factor);
    if (!std::isfinite(s) || s > 2147483647.0 || s < -2147483648.0) return false;
    out = (int32_t)std::llround(s);
    return true;
}

inline double rel_counts_to_user(InputScaleOp op, double factor, int32_t rel) noexcept
{
    if (!std::isfinite(factor) || !(factor > 0)) return (double)rel;
    if (op == InputScaleOp::Divide) return (double)rel * factor;
    return (double)rel / factor;
}

/* 由 1 个相对计数对应的用户单位分辨率决定小数位。counts 单位时为 0。 */
inline int user_unit_decimals(InputScaleOp op, double factor, bool unit_is_counts) noexcept
{
    if (unit_is_counts) return 0;
    if (!std::isfinite(factor) || !(factor > 0)) return 4;
    double res = (op == InputScaleOp::Divide) ? factor : (1.0 / factor);
    if (!std::isfinite(res) || !(res > 0)) return 4;
    int d = (int)std::ceil(-std::log10(res) - 1e-12);
    if (d < 0) d = 0;
    if (d > 9) d = 9;
    return d;
}

inline int32_t map_s_to_target(int32_t zero, int direction, int32_t s, bool& ok) noexcept
{
    int dir = (direction < 0) ? -1 : 1;
    int64_t t = (int64_t)zero + (int64_t)s * (int64_t)dir;
    if (t > 2147483647LL || t < -2147483648LL) {
        ok = false;
        return 0;
    }
    ok = true;
    return (int32_t)t;
}

/* s = (actual - zero) * direction，direction 为 ±1。 */
inline int32_t rel_s_from_actual(int32_t actual, int32_t zero, int direction, bool& ok) noexcept
{
    int dir = (direction < 0) ? -1 : 1;
    int64_t s = ((int64_t)actual - (int64_t)zero) * (int64_t)dir;
    if (s > 2147483647LL || s < -2147483648LL) {
        ok = false;
        return 0;
    }
    ok = true;
    return (int32_t)s;
}

#endif
