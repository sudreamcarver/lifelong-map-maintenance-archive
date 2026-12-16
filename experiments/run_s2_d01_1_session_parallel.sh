#!/usr/bin/env bash
# S2-D01：方块实际保持2个session，保证至少覆盖1个完整session。
# 前置2个基线session，删除后恢复12个session，总计16个session/run。
set -Eeuo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/lib/s2_parallel_common.bash"
run_s2_parallel 1 D01 16 "${SCRIPT_DIR}"
