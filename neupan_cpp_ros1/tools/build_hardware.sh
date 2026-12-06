#!/usr/bin/env bash
# Build against the existing chassis workspace; never starts CAN or motors.
set -euo pipefail
pkg="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
driver_ws="${NEUPAN_DRIVER_WS:-$HOME/work/mvp_ws}"
driver_setup="${NEUPAN_DRIVER_SETUP:-$driver_ws/devel/setup.bash}"
livox_ws="${NEUPAN_LIVOX_WS:-$HOME/work/ws_livox}"
export NEUPAN_LIVOX_CMAKE_DIR="${NEUPAN_LIVOX_CMAKE_DIR:-$livox_ws/devel/share/livox_ros_driver2/cmake}"
[[ -f "$NEUPAN_LIVOX_CMAKE_DIR/livox_ros_driver2Config.cmake" ]] || {
  echo "Missing existing Livox message package: $NEUPAN_LIVOX_CMAKE_DIR" >&2; exit 1;
}
[[ -f "$driver_setup" ]] || { echo "Missing driver setup: $driver_setup. Build yhs_can_msgs/yhs_can_control first." >&2; exit 1; }
set +u
source "$driver_setup"
set -u
python3 -c 'from yhs_can_msgs.msg import ctrl_cmd, ctrl_fb, io_fb; print("FW-mini ROS1 messages OK")'
export NEUPAN_OMNI_BUILD_ROOT="${NEUPAN_OMNI_BUILD_ROOT:-$HOME/neupan_omni_hardware_build}"
export NEUPAN_OMNI_WS="${NEUPAN_OMNI_WS:-$HOME/neupan_omni_hardware_ws}"
export NEUPAN_ROS1_SETUP="$driver_setup"
bash "$pkg/tools/build_ipc.sh" all
echo "Hardware environment includes chassis messages: source $NEUPAN_OMNI_BUILD_ROOT/activate.bash"
