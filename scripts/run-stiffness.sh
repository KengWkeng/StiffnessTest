#!/usr/bin/env bash
# 唯一推荐启动方式。不自动加载配置，不自动连接，不自动使能。
set -euo pipefail
ROOT="/home/liumj/projects/StiffnessTest-ethercat-first"
export LD_LIBRARY_PATH="/home/liumj/Qt/6.12.0/gcc_64/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export STIFFNESS_LOG_DIR="${STIFFNESS_LOG_DIR:-$ROOT/logs/sessions}"
mkdir -p "$STIFFNESS_LOG_DIR"
cd "$ROOT"
exec "$ROOT/build-igh/StiffnessTest" "$@"
