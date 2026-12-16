#!/usr/bin/env bash
# Compatibility entry: an explicit bag selection is now required.
set -Eeuo pipefail
exec bash "$(dirname -- "${BASH_SOURCE[0]}")/run_lilocbench_comparison_parallel.sh" stefanini "${1:?Specify static_0 or dynamics_0}"
