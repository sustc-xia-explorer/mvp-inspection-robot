#!/usr/bin/env bash
# V7E remaining 147 cases (all except BLOCK_hold 3) waiting for v7e_block idle.
# Extra args (e.g. --resume after interruption) are appended and override defaults.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
exec bash script/run_v7e_matrix_20261215.sh \
  --activate build_v7e/activate.bash \
  --output results_20261215/v7e_rest \
  --exclude-names BLOCK_hold_s07,BLOCK_hold_s19,BLOCK_hold_s42 \
  --wait-for-status results_20261215/v7e_block/matrix_status.json \
  --seconds 135 \
  "$@"
