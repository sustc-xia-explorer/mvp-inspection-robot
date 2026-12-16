#!/usr/bin/env bash
# Capture a key-sample RViz run on the private Xvfb display.
# usage: rviz_capture_20261214.sh <activate> <config> <scenario> <out> <label>
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
if [[ -e "$root/STOP_SIMULATION" ]]; then
  echo 'STOP_SIMULATION present; refusing to launch.' >&2
  exit 3
fi
activate="${1:?activate}"; config="${2:?config}"; scenario="${3:?scenario}"
out="${4:?out}"; label="${5:?label}"
export PATH="$root/display/usr/bin:$PATH"
export LIBGL_ALWAYS_SOFTWARE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
exec flock -x -w 7200 "$root/exclusive.lock" \
  xvfb-run -a -s "-screen 0 1500x960x24 -nolisten tcp" \
  bash "$root/script/rviz_capture_inner_20261214.sh" \
  "$out" "$scenario" "$config" "$label" "$activate"
