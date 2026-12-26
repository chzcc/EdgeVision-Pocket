#!/usr/bin/env bash
# Select the independent RAW10 -> CPU -> VSE path, without changing system state.
set -euo pipefail
here=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
export P2_SOFT_ISP=1 OMP_WAIT_POLICY=PASSIVE
exec bash "$here/run_live.sh" "$@"
