#!/usr/bin/env bash
# V7E 150-case serial matrix entry point (private build_v7e + private ROS).
# Usage (full 150 new output):
#   bash script/run_v7e_matrix_20261215.sh --activate build_v7e/activate.bash \
#     --output results_20261215/v7e_full_new --seconds 135
# Single/subset by name:
#   bash script/run_v7e_matrix_20261215.sh --activate build_v7e/activate.bash \
#     --output results_20261215/v7e_one --names BLOCK_hold_s07
# Dry-run: add --dry-run (no output dirs, no simulation).
# Resume same output after interruption: add --resume (skips only completed
# results whose node/profile SHA match this V7E build/config).
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
activate="$root/build_v7e/activate.bash"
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
cd "$root"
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
if [[ "$node_sha" != "251d392965d63013b9e649c546a499218c2ef7d3c89c7c3557c72cab04ebc7c3" ]]; then
  echo "unexpected V7E node SHA256: $node_sha" >&2
  exit 1
fi
exec python3 -u script/run_v7e_matrix_20261215.py "${args[@]}"
