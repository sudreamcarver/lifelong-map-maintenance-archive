#!/usr/bin/env bash
set -Eeuo pipefail
exec bash "$(dirname -- "${BASH_SOURCE[0]}")/run_lilocbench_comparison_parallel.sh" stefanini dynamics_0
