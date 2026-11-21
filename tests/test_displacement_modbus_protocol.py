#!/usr/bin/env python3
"""说明书示例与协议头常量的无硬件核对。

本环境可能没有 C++ 编译器。权威测试仍是同目录的
test_displacement_modbus_protocol.cpp；本脚本只复现同一组向量，
并核对头文件中的常量，不能代替编译该头文件。
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

HEADER = Path(__file__).resolve().parents[1] / "devices" / "DisplacementModbusProtocol.h"


def parse_int_literal(value: str) -> int:
    value = value.strip()
    return int(value, 16) if value.lower().startswith("0x") else int(value)


def parse_u16_constants(text: str) -> dict[str, int]:
    pattern = re.compile(
        r"inline constexpr std::uint16_t (\w+)\s*=\s*([^;]+);"
    )
    return {name: parse_int_literal(val) for name, val in pattern.findall(text)}


def parse_int_constants(text: str) -> dict[str, int]:
    pattern = re.compile(r"inline constexpr int (\w+)\s*=\s*(-?\d+);")
    return {name: int(val) for name, val in pattern.findall(text)}


def parse_double_constants(text: str) -> dict[str, float]:
    pattern = re.compile(r"inline constexpr double (\w+)\s*=\s*([0-9.]+);")
    return {name: float(val) for name, val in pattern.findall(text)}


def decode_displacement_mm(regs: list[int]) -> tuple[bool, int, float, str | None]:
    if len(regs) < 2:
        return False, 0, 0.0, "need two holding registers starting at 0x0037"
    raw_u = ((regs[0] & 0xFFFF) << 16) | (regs[1] & 0xFFFF)
    raw = raw_u - 0x100000000 if raw_u >= 0x80000000 else raw_u
    return True, raw, raw / 10000.0, None


def is_zero_write_echo(address: int, values: list[int] | None) -> bool:
    if address != 0x0036:
        return False
    if not values:
        return True
    return values[0] == 0x0001


def main() -> int:
    text = HEADER.read_text(encoding="utf-8")
    u16 = parse_u16_constants(text)
    ints = parse_int_constants(text)
    doubles = parse_double_constants(text)
    failed = 0

    def check(cond: bool, name: str) -> None:
        nonlocal failed
        if cond:
            print(f"PASS: {name}")
        else:
            print(f"FAIL: {name}", file=sys.stderr)
            failed += 1

    check(u16["kDisplacementRegister"] == 0x0037, "read address 0x0037")
    check(u16["kDisplacementRegisterCount"] == 2, "read two registers")
    check(u16["kZeroRegister"] == 0x0036 and u16["kZeroValue"] == 0x0001, "zero write 0x0036=0x0001")
    check(
        u16["kAddressRegister"] == 0x0030
        and u16["kBaudRegister"] == 0x0031
        and u16["kParityStopRegister"] == 0x0032,
        "parameter registers 0x30-0x32",
    )
    check(ints["kDefaultBaudRate"] == 38400, "default baud 38400")
    check(ints["kInterFrameGapMs"] == 30, "inter-frame 30 ms")
    check(doubles["kCountsPerMillimetre"] == 10000.0, "1 count = 100 nm = 1/10000 mm")

    ok, raw, mm, _ = decode_displacement_mm([0x0001, 0xE240])
    check(ok and raw == 123456 and abs(mm - 12.3456) < 1e-12, "example1 0x0001E240 -> 12.3456 mm")

    ok, raw, mm, _ = decode_displacement_mm([0xFFFF, 0xFF24])
    check(ok and raw == -220 and abs(mm - (-0.0220)) < 1e-12, "example2 0xFFFFFF24 -> -0.0220 mm")

    ok, raw, mm, _ = decode_displacement_mm([0x0000, 0x0000])
    check(ok and raw == 0 and mm == 0.0, "zero counts")

    ok, raw, _, err = decode_displacement_mm([0x0001])
    check((not ok) and err is not None, "assumption H1: short PDU is invalid")

    check(is_zero_write_echo(0x0036, [0x0001]), "zero write echo accepted")
    check(not is_zero_write_echo(0x0037, [0x0001]), "echo address must be 0x0036")
    check(not is_zero_write_echo(0x0036, [0x0000]), "echo value must be 0x0001")
    check(is_zero_write_echo(0x0036, None), "empty write echo accepted by address")

    print("NOTE: exception codes are not specified in the manual (assumption H1).")
    print("NOTE: timeout is not specified in the manual (assumption H2).")
    print("NOTE: this test does not verify Qt sendWriteRequest function code (assumption H3).")
    print("NOTE: this test does not verify 30 ms inter-frame spacing on the bus (assumption H4).")
    print("NOTE: C++ header was not compiled here; this script is a companion check only.")

    if failed:
        print(f"{failed} test(s) failed", file=sys.stderr)
        return 1
    print("all displacement protocol companion checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
