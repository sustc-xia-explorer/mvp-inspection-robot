#!/usr/bin/env bash
# Strictly serial indoor matrix entry point.  One simulation at a time; each
# case takes the shared exclusive.lock inside the Python runner.
# Select the build explicitly, e.g.
#   --activate build_v4/activate.bash
#   --config neupan_cpp_ros1/config/profiles/ros1/<v4>.yaml
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
activate="${NEUPAN_ACTIVATE:-$root/build/activate.bash}"
args=()
while (($#)); do
  case "$1" in
    --activate)
      activate="${2:?missing activate path}"
      shift ;;
    *) args+=("$1") ;;
  esac
  shift
done
source "$activate"
if [[ "${ROS_VERSION:-}" != 1 ]]; then
  echo 'ROS1 environment is required.' >&2
  exit 1
fi
package_path="$(readlink -f "$(rospack find neupan_cpp_ros1)")"
if [[ "$package_path" != "$(readlink -f "$root/neupan_cpp_ros1")" ]]; then
  echo "rospack package $package_path is not the private workspace copy $root/neupan_cpp_ros1" >&2
  exit 1
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
node_bin="${NEUPAN_OMNI_NODE_BINARY:-$(catkin_find --first-only --libexec neupan_cpp_ros1 neupan_node)}"
node_sha="$(sha256sum "$node_bin" | cut -d' ' -f1)"
printf 'activate=%s\nworkspace=%s\npackage=%s\nnode=%s\nnode_sha256=%s\n' \
  "$activate" "$root" "$package_path" "$node_bin" "$node_sha"
runner="$package_path/test/run_indoor_dynamic_matrix.py"
if [[ ! -f "$runner" ]]; then
  runner="$root/neupan_cpp_ros1/test/run_indoor_dynamic_matrix.py"
fi
exec python3 -u "$runner" "${args[@]}"
