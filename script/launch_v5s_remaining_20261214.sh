#!/usr/bin/env bash
# Detached serial runner for the remaining 129 V5S mc012 cases (A/B/C/D minus 3).
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
if [[ -e "$root/STOP_SIMULATION" ]]; then
  echo 'STOP_SIMULATION present; refusing to launch.' >&2
  exit 3
fi
names_file="${1:?missing names file}"
out="${2:?missing output dir}"
log="${3:?missing log path}"
pidfile="${4:?missing pid file}"
names="$(cat "$names_file")"
setsid nohup bash "$root/script/run_indoor_matrix_20261214.sh" \
  --activate build_v5s/activate.bash \
  --fixtures "$root/results_20261214/fixtures_p15_v5" \
  --config "$root/neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v5s_mc012.yaml" \
  --output "$out" --seconds 135 --groups A,B,C,D --names "$names" \
  </dev/null >"$log" 2>&1 &
pid=$!
disown "$pid" 2>/dev/null || true
printf '%s\n' "$pid" >"$pidfile"
echo "PID=$pid OUT=$out LOG=$log"
