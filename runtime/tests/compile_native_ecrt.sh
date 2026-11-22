#!/usr/bin/env bash
# 用官方 ecrt.h 只编译 IghPort.cpp，不链接、不请求主站、不访问硬件。
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
HEADER="${IGH_INCLUDE_DIR:-/workspace/rk3562-rt/ethercat/include}"
OUT="${1:-/tmp/IghPort.native.o}"
if [[ ! -f "$HEADER/ecrt.h" ]]; then
    echo "缺少官方 ecrt.h: $HEADER/ecrt.h" >&2
    exit 1
fi
g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror -c \
    -DBENCH_IGH_PROVIDE_NATIVE \
    -I "$ROOT/runtime/include" \
    -I "$HEADER" \
    -o "$OUT" \
    "$ROOT/runtime/src/IghPort.cpp"
echo "compiled $OUT"
echo "header $HEADER/ecrt.h"
sha256sum "$HEADER/ecrt.h"
echo "undefined ecrt symbols:"
nm -u "$OUT" | awk '/ecrt_/ {print}'
