#!/bin/bash
# Only offline code, simulator dependencies, profiles and tests. Extract
# inside a new empty directory. Calibration is read from XML without starting ROS.
set -euo pipefail
source "$(dirname "$0")/env.sh"
label=${1:?Name this snapshot}
shift
mkdir -p "$E/transfer"
dest="$E/transfer/$label.tar.gz"
test ! -e "$dest"
cd "$P"/..
sources=(
  neupan_cpp_ros1/{launch/fw_mini_tf.launch,core,test/core,test/tune_v11,test/composite_v11,src/dynamic_approach.hpp,src/livox_noise_quality.hpp,src/spatial_support.hpp}
  neupan_cpp_ros1/scripts/{fw_mini_sim_sensor,fw_mini_sim_localization,fw_mini_sim_ros,command_guard,dual_ackermann_plant,dual_ackermann_global,grid_astar,dynamic_obstacles,planar_kinematics,rviz_sim,simulation_test}.py
  neupan_cpp_ros1/test/{core_showcase,stress_omni_navigation,tune_omni_corridor,validate_dual_ackermann,validate_dual_continuous,validate_live_avoidance,validate_speed,validate_traffic_matrix}.py
  "$@")
if [[ -e STOP_SIMULATION ]];then sources+=(STOP_SIMULATION);fi
if [[ ${FULL_FIXTURES:-0} == 1 ]];then
 sources+=(
  LICENSE
  neupan_cpp_ros1/{config,models,test/data}
  docs/validation/{fixtures_p15_v5,fixtures_v5_20261214}
  docs/validation/replays_147/*/replay.html)
else
 sources+=(neupan_cpp_ros1/config/{fw_mini_sim_sensor.yaml,fw_mini_perception.yaml,calibration/mid360s_angles_20261222.npz})
fi
tar --exclude='__pycache__' --exclude='*.pyc' --exclude='.git' -czf "$dest" "${sources[@]}"
(cd "$E/transfer" && sha256sum "$label.tar.gz" |tee "$label.sha256" && du -h "$label.tar.gz")
