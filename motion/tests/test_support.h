#ifndef MOTION_TEST_SUPPORT_H
#define MOTION_TEST_SUPPORT_H

#include <cmath>
#include <cstdio>
#include <cstdlib>

static int g_failed = 0;
static int g_passed = 0;

inline void expect_true(bool cond, const char *name)
{
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", name);
        ++g_failed;
    } else {
        std::printf("PASS: %s\n", name);
        ++g_passed;
    }
}

inline void expect_eq_i(long actual, long expected, const char *name)
{
    if (actual != expected) {
        std::fprintf(stderr, "FAIL: %s (actual=%ld expected=%ld)\n", name, actual, expected);
        ++g_failed;
    } else {
        std::printf("PASS: %s\n", name);
        ++g_passed;
    }
}

inline void expect_near(double actual, double expected, double eps, const char *name)
{
    if (std::fabs(actual - expected) > eps) {
        std::fprintf(stderr, "FAIL: %s (actual=%.10f expected=%.10f)\n", name, actual, expected);
        ++g_failed;
    } else {
        std::printf("PASS: %s\n", name);
        ++g_passed;
    }
}

inline int test_summary(const char *suite)
{
    if (g_failed != 0) {
        std::fprintf(stderr, "%s: %d failed, %d passed\n", suite, g_failed, g_passed);
        return 1;
    }
    std::printf("%s: all %d tests passed\n", suite, g_passed);
    return 0;
}

#endif
