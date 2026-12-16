#!/usr/bin/env bash
# Isolated ROS1 simulation. No hardware bringup or chassis publishers.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
pkg="$root/neupan_cpp_ros1"
source "$root/script/dual_profile.bash"
profile=default
check_only=false
scene=corridor
mode=auto
options=()
show_help() {
  cat <<'EOF'
用法  bash script/start_dynamic_avoidance.sh [场景] [--indoor-v7] [--check-only] [--headless | --manual] [--seed 数字]
场景  corridor  square  crossing  reversal  occlusion  gate  blocked  opposing  all
默认在独立 ROS master 上启动 RViz，自动发目标，到达或超时后保存记录并退出。
--headless  不开窗口，适合 SSH 批量验证
--manual    在 RViz 用 2D Nav Goal 选目标，Ctrl+C 结束
--seed      只适用于 corridor 和 square
--fixed-speed  关闭 ROS 横穿减速以便对照，规划器自身的限速和停车仍然生效
可选环境变量  NEUPAN_ACTIVATE  NEUPAN_RESULT_ROOT
EOF
}
while (($#)); do
  case "$1" in
    -h|--help) show_help; exit 0 ;;
    --indoor-v7) profile=v7 ;;
    --check-only) check_only=true ;;
    --manual|--headless)
      [[ "$mode" == auto ]] || { echo '只能选择一种运行模式。' >&2; exit 2; }
      mode="${1#--}" ;;
    --seed)
      [[ "${2:-}" =~ ^[0-9]+$ ]] || { echo 'seed 需要非负整数。' >&2; exit 2; }
      options+=(--seed "$2"); shift ;;
    --fixed-speed) options+=(--fixed-speed) ;;
    corridor|square|crossing|reversal|occlusion|gate|blocked|opposing|all) scene="$1" ;;
    *) show_help >&2; exit 2 ;;
  esac
  shift
done
if [[ "$mode" == manual && ( "$scene" == all || ${#options[@]} -gt 0 ) ]]; then
  echo '手动模式只支持一个场景的默认参数。' >&2; exit 2
fi
if [[ "$scene" != corridor && "$scene" != square && " ${options[*]} " == *" --seed "* ]]; then
  echo '固定轨迹场景不使用随机种子。' >&2; exit 2
fi
neupan_select_profile "$pkg" "$profile" "$pkg/config/fw_mini_dual_ackermann.yaml"
if [[ "$mode" != headless && -z "${DISPLAY:-}" ]]; then
  echo '未找到图形桌面，SSH 可使用 --headless。' >&2; exit 2
fi
activate="${NEUPAN_ACTIVATE:-}"
if [[ -z "$activate" && -f "$root/build/activate.bash" ]]; then activate="$root/build/activate.bash"; fi
if [[ -z "$activate" && "${ROS_VERSION:-}" != 1 ]]; then activate="$HOME/neupan_omni_hardware_build/activate.bash"; fi
if [[ -n "$activate" ]]; then
  [[ -f "$activate" ]] || { echo "缺少 ROS1 环境文件 $activate" >&2; exit 1; }
  source "$activate"
fi
if [[ "${ROS_VERSION:-}" != 1 || "$(readlink -f "$(rospack find neupan_cpp_ros1)")" != "$pkg" ]]; then
  echo "ROS 环境与 $pkg 不匹配，请设置 NEUPAN_ACTIVATE 指向该版本的 activate.bash。" >&2; exit 1
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset ROS_HOSTNAME ROS_NAMESPACE
export ROS_IP=127.0.0.1
out="${NEUPAN_RESULT_ROOT:-$HOME/neupan_sim_results}/dynamic_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$out"
echo "本次记录 $out"
if [[ "$mode" == manual ]]; then
  port="$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1])')"
  export ROS_MASTER_URI="http://127.0.0.1:$port" ROS_HOME="$out/ros_home" ROS_LOG_DIR="$out/ros_logs"
  exec roslaunch -p "$port" "$pkg/launch/sim_dynamic_avoidance.launch" \
    "scenario_file:=$pkg/config/scenario_dynamic_$scene.yaml" "config_file:=$config" "output:=$out/world" auto_goal:=false use_rviz:=true
fi
if [[ "$mode" == auto ]]; then options+=(--rviz); fi
scenes=("$scene")
if [[ "$scene" == all ]]; then scenes=(corridor square crossing reversal occlusion gate blocked opposing); fi
status=0
for name in "${scenes[@]}"; do
  echo "运行 $name"
  python3 "$pkg/test/validate_dynamic_ros.py" --scenario "$pkg/config/scenario_dynamic_$name.yaml" \
    --config "$config" --output "$out/$name" "${options[@]}" || status=1
done
if compgen -G "$out/*/verification.json" >/dev/null; then
  python3 "$pkg/tools/export_dynamic_replay.py" "$out" --output "$out/replay.html"
else
  echo "没有完成的验证记录，详见 $out 下的 launch.log。" >&2
  exit 1
fi
exit "$status"
