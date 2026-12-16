#!/usr/bin/env bash
set -o pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
out="$1" bag="$2" start="$3" dur="$4" label="$5"
cd "$root"
source build_v7e/activate.bash
export DISABLE_ROS1_EOL_WARNINGS=1
port=$(( (RANDOM % 2000) + 39000 ))
export ROS_MASTER_URI="http://127.0.0.1:${port}"
export ROS_IP=127.0.0.1 ROS_HOSTNAME=127.0.0.1
export ROS_HOME="$out/ros_home" ROS_LOG_DIR="$out/ros_logs"
mkdir -p "$out/shots" "$ROS_HOME" "$ROS_LOG_DIR"
if [[ -e "$root/STOP_SIMULATION" ]]; then echo STOP_SIMULATION present >&2; exit 3; fi
roscore -p "$port" >"$out/roscore.log" 2>&1 &
MPID=$!
RVPID=""; PLAY=""
cleanup() {
  [[ -n "$PLAY" ]] && kill "$PLAY" 2>/dev/null || true
  [[ -n "$RVPID" ]] && kill "$RVPID" 2>/dev/null || true
  kill "$MPID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT
sleep 3
rosparam set /use_sim_time true >/dev/null 2>&1 || true
rviz -d "$root/neupan_cpp_ros1/rviz/fw_mini_dynamic.rviz" >"$out/rviz.log" 2>&1 &
RVPID=$!
sleep 6
echo "play start=$(date '+%F %T') label=$label bag=$bag -s $start -u $dur" >"$out/capture.log"
rosbag play -q --clock --hz=20 -d 1 -s "$start" -u "$dur" "$bag" >"$out/play.log" 2>&1 &
PLAY=$!
for i in 1 2 3 4 5 6 7 8 9 10; do
  sleep 2
  python3 -I "$root/script/xvfb_screenshot.py" \
    "$out/shots/shot_$(printf '%02d' "$i").png" >>"$out/capture.log" 2>&1 || true
  if ! kill -0 "$PLAY" 2>/dev/null; then break; fi
done
wait "$PLAY"; rc=$?
echo "play rc=$rc end=$(date '+%F %T')" >>"$out/capture.log"
sleep 1
python3 -I "$root/script/xvfb_screenshot.py" "$out/shots/shot_final.png" >>"$out/capture.log" 2>&1 || true
echo "rviz_rc_alive=$(kill -0 "$RVPID" 2>/dev/null && echo yes || echo no)" >>"$out/capture.log"
exit "$rc"
