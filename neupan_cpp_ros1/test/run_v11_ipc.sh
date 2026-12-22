#!/usr/bin/env bash
# Run a single isolated V11 matrix. No physical drivers, motor enable or CAN access.
set -eo pipefail
if (( $# < 2 || $# > 3 )); then
  echo 'Usage: run_v11_ipc.sh BACKEND NEW_DIR [all|core|ros|near]' >&2
  exit 2
fi
pkg=$(realpath "$(dirname "$0")/..")
if [[ -e "$pkg/../STOP_SIMULATION" ]]; then echo "STOP_SIMULATION present" >&2; exit 3; fi
backend=$(realpath "$1")
out=$(realpath -m "$2")
mode=${3:-all}
cfg="$pkg/test/data/fw_mini_speed_v11_ipc_sim.yaml"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export LD_LIBRARY_PATH="$HOME/.local/neupan-noetic/lib:${LD_LIBRARY_PATH:-}"
case "$mode" in all|ros|core|near) ;; *) echo "Unknown suite $mode" >&2; exit 2;; esac
if [[ $mode != ros ]]; then test -x "$backend"; fi
if [[ $mode == ros || $mode == all ]]; then
  if [[ "$(realpath "$(rospack find neupan_cpp_ros1)")" != "$pkg" ]]; then
    echo 'Source the isolated ROS1 workspace first' >&2
    exit 2
  fi
fi
exec 9>"$HOME/.neupan_v11_sim.lock"
flock -n 9 || { echo 'Another V11 run is active' >&2; exit 3; }
mkdir "$out"
rc=0
core_run() {
  local suite=$1 code=0
  shift
  python3 "$pkg/test/validate_speed.py" --backend "$backend" --config "$cfg" \
    --ideal-chassis --save-plans --output "$out/$suite" "$@" || code=$?
  test -f "$out/$suite/summary.json"
  if (( code )); then
    (( code == 1 )) || exit "$code"
    rc=1
  fi
  python3 "$pkg/test/audit_speed.py" "$out/$suite"
  python3 "$pkg/test/export_core_demo.py" "$out/$suite" --output "$out/$suite.html"
}
if [[ $mode == near ]]; then
  core_run near --cases near --seeds 19
elif [[ $mode == all || $mode == core ]]; then
  core_run full --seeds 7,19,42
  core_run demo --cases weave,promenade,atrium --seeds 7,19,42
fi
if [[ $mode == all || $mode == ros ]]; then
  python3 "$pkg/test/speed_ros_scenarios.py" "$out/fixtures"
  runs=()
  for name in stay_42 cross80_7 opposing_7 block_7; do
    case_dir="$out/ros_$name"
    python3 "$pkg/test/validate_indoor_dynamic_ros.py" --config "$cfg" \
      --scenario "$out/fixtures/$name.yaml" --output "$case_dir" --seconds 60 || rc=1
    test -f "$case_dir/verification.json"
    python3 "$pkg/test/audit_v11_ros.py" "$case_dir"
    runs+=("$case_dir")
  done
  python3 "$pkg/tools/export_dynamic_replay.py" "${runs[@]}" --output "$out/ros.html"
fi
exit "$rc"
