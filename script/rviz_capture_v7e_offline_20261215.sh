#!/usr/bin/env bash
# Offline RViz screenshot from an existing V7D rosbag using a private master
# and Xvfb (no simulator/validator process, no hardware publishers).
set -uo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
out="${1:?out}"; bag="${2:?bag}"; start="${3:?start_s}"; dur="${4:?duration_s}"
label="${5:?label}"
cd "$root"
export PATH="$root/display/usr/bin:$PATH"
export LIBGL_ALWAYS_SOFTWARE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
exec xvfb-run -a -s "-screen 0 1500x960x24 -nolisten tcp" \
  bash "$root/script/rviz_capture_v7e_offline_inner_20261215.sh" \
  "$out" "$bag" "$start" "$dur" "$label"
