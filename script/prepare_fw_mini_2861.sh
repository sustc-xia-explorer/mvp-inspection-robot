#!/usr/bin/env bash
# Build an isolated ROS overlay. Keep the verified 2861 executable out of catkin.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd -P)
ws="$root/build/ros2861"
if [[ -e "$ws/src/neupan_cpp_ros1" && "$(realpath "$ws/src/neupan_cpp_ros1")" != "$root/neupan_cpp_ros1" ]]; then
    echo 'Existing overlay points to another package' >&2
    exit 1
fi
mkdir -p "$ws/src"
if [[ ! -e "$ws/src/neupan_cpp_ros1" ]]; then
    ln -s "$root/neupan_cpp_ros1" "$ws/src/neupan_cpp_ros1"
fi
source /opt/ros/noetic/setup.bash
source "$HOME/work/mvp_ws/devel/setup.bash" --extend
source "$HOME/work/ws_livox/devel/setup.bash" --extend
prefix="${NEUPAN_PREFIX:-$HOME/.local/neupan-noetic}"
catkin_make -C "$ws" -j2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF \
    -DNEUPAN_ROS1_CORE_TESTS=OFF -DNEUPAN_BUILD_LIVOX_FILTER=ON \
    -DPYTHON_EXECUTABLE=/usr/bin/python3 -DOsqpEigen_DIR="$prefix/lib/cmake/OsqpEigen" \
    -Dosqp_DIR="$prefix/lib/cmake/osqp" --make-args livox_local_filter_node neupan_confirmation_node
cat > "$ws/activate.bash" <<'ACTIVATE'
_neupan_ws=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
_neupan_root=$(cd "$_neupan_ws/../.." && pwd -P)
source /opt/ros/noetic/setup.bash
source "$HOME/work/mvp_ws/devel/setup.bash" --extend
source "$HOME/work/ws_livox/devel/setup.bash" --extend
source "$_neupan_ws/devel/setup.bash" --extend
export ROS_PACKAGE_PATH="$_neupan_ws/src:$ROS_PACKAGE_PATH"
export NEUPAN_OMNI_PACKAGE_ROOT="$_neupan_root/neupan_cpp_ros1"
export NEUPAN_OMNI_NODE_BINARY="$_neupan_root/runtime/local_runtime/neupan_ros1_sim_backend"
unset _neupan_ws _neupan_root
ACTIVATE
echo "Installed $ws/activate.bash"
