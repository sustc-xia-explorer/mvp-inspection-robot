#!/usr/bin/env bash
# V7C remaining 147-case serial queue wrapper (waits for BLOCK queue idle).
set -o pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
source build_v7/activate.bash
if [[ "${ROS_VERSION:-}" != 1 ]]; then
  echo 'ROS1 environment is required.' >&2
  exit 1
fi
package_path="$(readlink -f "$(rospack find neupan_cpp_ros1)")"
if [[ "$package_path" != "$(readlink -f "$root/neupan_cpp_ros1")" ]]; then
  echo "rospack package $package_path is not private workspace copy $root/neupan_cpp_ros1" >&2
  exit 1
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
node_bin="${NEUPAN_OMNI_NODE_BINARY:-$(catkin_find --first-only --libexec neupan_cpp_ros1 neupan_node)}"
node_sha="$(sha256sum "$node_bin" | cut -d' ' -f1)"
printf 'activate=build_v7/activate.bash\nworkspace=%s\npackage=%s\nnode=%s\nnode_sha256=%s\n' \
  "$root" "$package_path" "$node_bin" "$node_sha"
if [[ -e STOP_SIMULATION ]]; then
  echo "ABORT STOP_SIMULATION present before rest queue" >&2
  exit 3
fi
python3 -I ipc_guard.py --check
exec python3 -u script/run_v7c_rest_20261215.py \
  --output results_20261215/v7c_rest \
  --config neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml \
  --seconds 135 \
  --wait-block-status results_20261215/v7c_block/matrix_status.json
