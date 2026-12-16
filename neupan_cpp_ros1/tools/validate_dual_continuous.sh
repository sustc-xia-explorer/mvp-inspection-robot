#!/usr/bin/env bash
# Offline C++ / finite-steering regression. No ROS master, SSH or CAN.
set -euo pipefail
pkg="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
build="${NEUPAN_DUAL_SMOOTH_BUILD:-$HOME/work/neupan_dual_smooth_build}"
prefix="${NEUPAN_DUAL_PREFIX:-$HOME/.local/neupan-noetic}"
source "$pkg/../script/dual_profile.bash"
neupan_dual_validation_args "$pkg/config/fw_mini_dual_ackermann_smooth.yaml" "$@"
output="${output:-$HOME/neupan_sim_results/dual_smooth_$(date +%Y%m%d_%H%M%S)}"
cmake -S "$pkg/core" -B "$build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$prefix" -DNEUPAN_ROS1_CORE_TESTS=ON
cmake --build "$build" -j2
ctest --test-dir "$build" --output-on-failure
python3 "$pkg/test/validate_dual_continuous.py" \
  --binary "$build/neupan_ros1_sim_backend" \
  --planner "$config" \
  --output "$output" --cases all
