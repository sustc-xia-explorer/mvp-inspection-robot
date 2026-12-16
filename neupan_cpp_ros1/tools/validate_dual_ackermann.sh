#!/usr/bin/env bash
# Local standalone build/regression only. Never starts ROS, SSH, CAN or motors.
set -euo pipefail
pkg="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
build="${NEUPAN_DUAL_BUILD:-$HOME/work/neupan_dual_ackermann_build}"
source "$pkg/../script/dual_profile.bash"
neupan_dual_validation_args "$pkg/config/fw_mini_dual_ackermann.yaml" "$@"
output="${output:-$HOME/neupan_sim_results/dual_ackermann_$(date +%Y%m%d_%H%M%S)}"
prefix="${NEUPAN_DUAL_PREFIX:-$HOME/.local/neupan-noetic}"
cmake -S "$pkg/core" -B "$build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$prefix" -DNEUPAN_ROS1_CORE_TESTS=ON
cmake --build "$build" -j2
ctest --test-dir "$build" --output-on-failure
validation_status=0
python3 "$pkg/test/validate_dual_ackermann.py" --binary "$build/neupan_ros1_sim_backend" \
  --planner "$config" --output "$output" --no-plots || validation_status=$?
python3 "$pkg/test/report_dual_ackermann.py" "$output" --record-local-host
exit "$validation_status"
