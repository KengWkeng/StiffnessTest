#ifndef STIFFNESS_SAFETY_HOOKS_H
#define STIFFNESS_SAFETY_HOOKS_H

/* 空安全接口。设备没有 STO。这些函数无动作，也不表示安全停止已经就绪。 */

struct SafetyView;

struct SafetyHooks {
    void (*request_safety_stop)(void* ctx) noexcept;
    void (*check_limits)(void* ctx, const SafetyView* view) noexcept;
    void (*check_force)(void* ctx, const SafetyView* view) noexcept;
    void* ctx;
};

inline void null_request_safety_stop(void*) noexcept {}
inline void null_check_limits(void*, const SafetyView*) noexcept {}
inline void null_check_force(void*, const SafetyView*) noexcept {}

inline SafetyHooks null_safety_hooks()
{
    SafetyHooks h;
    h.request_safety_stop = null_request_safety_stop;
    h.check_limits = null_check_limits;
    h.check_force = null_check_force;
    h.ctx = 0;
    return h;
}

#endif
