#include "devices/DisplacementModbusProtocol.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

static int g_failed = 0;

static void expect_true(bool cond, const char *name)
{
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", name);
        ++g_failed;
    } else {
        std::printf("PASS: %s\n", name);
    }
}

static void expect_eq_i32(std::int32_t actual, std::int32_t expected, const char *name)
{
    if (actual != expected) {
        std::fprintf(stderr, "FAIL: %s (actual=%d expected=%d)\n", name,
                     static_cast<int>(actual), static_cast<int>(expected));
        ++g_failed;
    } else {
        std::printf("PASS: %s\n", name);
    }
}

static void expect_near(double actual, double expected, double eps, const char *name)
{
    if (std::fabs(actual - expected) > eps) {
        std::fprintf(stderr, "FAIL: %s (actual=%.10f expected=%.10f)\n", name, actual, expected);
        ++g_failed;
    } else {
        std::printf("PASS: %s\n", name);
    }
}

int main()
{
    using namespace displacement_modbus;

    expect_true(kDisplacementRegister == 0x0037, "read address 0x0037");
    expect_true(kDisplacementRegisterCount == 2, "read two registers");
    expect_true(kZeroRegister == 0x0036 && kZeroValue == 0x0001, "zero write 0x0036=0x0001");
    expect_true(kAddressRegister == 0x0030 && kBaudRegister == 0x0031
                    && kParityStopRegister == 0x0032,
                "parameter registers 0x30-0x32");
    expect_true(kDefaultBaudRate == 38400, "default baud 38400");
    expect_true(kInterFrameGapMs == 30, "inter-frame 30 ms");
    expect_near(kCountsPerMillimetre, 10000.0, 0.0, "1 count = 100 nm = 1/10000 mm");

    // 说明书示例 1：01 03 04 00 01 E2 40 ... → 0x0001E240 = 123456 → 12.3456 mm
    const std::uint16_t example1[] = {0x0001, 0xE240};
    const auto d1 = decodeDisplacementMm(example1, 2);
    expect_true(d1.ok, "example1 decodes");
    expect_eq_i32(d1.rawCounts, 123456, "example1 raw counts");
    expect_near(d1.value_mm, 12.3456, 1e-12, "example1 mm = raw/10000");

    // 说明书示例 2：01 03 04 FF FF FF 24 ... → 0xFFFFFF24 = -220 → -0.0220 mm
    const std::uint16_t example2[] = {0xFFFF, 0xFF24};
    const auto d2 = decodeDisplacementMm(example2, 2);
    expect_true(d2.ok, "example2 decodes");
    expect_eq_i32(d2.rawCounts, -220, "example2 raw counts (two's complement)");
    expect_near(d2.value_mm, -0.0220, 1e-12, "example2 mm = raw/10000");

    const std::uint16_t zero[] = {0x0000, 0x0000};
    const auto d0 = decodeDisplacementMm(zero, 2);
    expect_true(d0.ok && d0.rawCounts == 0 && d0.value_mm == 0.0, "zero counts");

    const std::uint16_t minv[] = {0x8000, 0x0000};
    const auto dmin = decodeDisplacementMm(minv, 2);
    expect_true(dmin.ok, "int32 min decodes");
    expect_eq_i32(dmin.rawCounts, static_cast<std::int32_t>(0x80000000), "int32 min raw");

    const auto shortFrame = decodeDisplacementMm(example1, 1);
    expect_true(!shortFrame.ok && shortFrame.error != nullptr, "assumption H1: short PDU is invalid");

    const auto nullFrame = decodeDisplacementMm(nullptr, 2);
    expect_true(!nullFrame.ok, "null register pointer is invalid");

    const std::uint16_t zeroEcho[] = {kZeroValue};
    expect_true(isZeroWriteEcho(kZeroRegister, zeroEcho, 1), "zero write echo accepted");
    expect_true(!isZeroWriteEcho(kDisplacementRegister, zeroEcho, 1), "echo address must be 0x0036");
    const std::uint16_t badEcho[] = {0x0000};
    expect_true(!isZeroWriteEcho(kZeroRegister, badEcho, 1), "echo value must be 0x0001");

    expect_true(isZeroWriteEcho(kZeroRegister, nullptr, 0), "empty write echo accepted by address");

    // 明确写出未在说明书中出现、测试也不假装已经覆盖的项。
    std::printf("NOTE: exception codes are not specified in the manual (assumption H1).\n");
    std::printf("NOTE: timeout is not specified in the manual (assumption H2).\n");
    std::printf("NOTE: this test does not verify Qt sendWriteRequest function code (assumption H3).\n");
    std::printf("NOTE: this test does not verify 30 ms inter-frame spacing on the bus (assumption H4).\n");

    if (g_failed != 0) {
        std::fprintf(stderr, "%d test(s) failed\n", g_failed);
        return 1;
    }
    std::printf("all displacement protocol tests passed\n");
    return 0;
}
