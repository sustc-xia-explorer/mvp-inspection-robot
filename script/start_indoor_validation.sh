#!/usr/bin/env bash
# IPC simulation only. Uses a private ROS master and virtual chassis.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
pkg="$root/neupan_cpp_ros1"
source "$root/script/dual_profile.bash"
scene=indoor_mixed
profile=
check_only=false
if [[ "${1:-}" == --indoor-v7 ]]; then profile=v7; shift; fi
if (($#)) && [[ "$1" != --* || "$1" == --help ]]; then scene="$1"; shift; fi
case "$scene" in
  -h|--help)
    echo 'bash script/start_indoor_validation.sh indoor_mixed [--width-cm 134] [--profile v2|v3|v7|trial16 或 --indoor-v7] [--check-only] [--rviz]'
    echo '可用场景为 indoor_empty、indoor_static、indoor_mixed、indoor_triple 和原 8 个动态场景。all 跑原 11 场。'
    echo '默认使用 V3，trial16 仅用于仿真对照。货架间距为 110 到 200 的整数厘米。'
    exit 0 ;;
  indoor_empty|indoor_static|indoor_mixed|indoor_triple|corridor|square|crossing|reversal|occlusion|gate|blocked|opposing|all) ;;
  *) printf 'Unknown scene %s\n' "$scene" >&2; exit 2 ;;
esac
width=
args=()
while (($#)); do
  case "$1" in
    --width-cm) width="${2:?缺少货架间距}"; shift ;;
    --profile|--indoor-v7)
      [[ -z "$profile" ]] || { echo '只能指定一次配置' >&2; exit 2; }
      if [[ "$1" == --profile ]]; then profile="${2:?缺少配置名}"; shift; else profile=v7; fi ;;
    --check-only) check_only=true ;;
    --headless) ;;
    --config*|--scenario*|--output*) echo '使用 --profile 和 --width-cm 选择参数及场景。' >&2; exit 2 ;;
    *) args+=("$1") ;;
  esac
  shift
done
if [[ "$scene" == indoor_empty && -z "$width" ]]; then width=162; fi
if [[ -n "$width" ]]; then
  if [[ ! "$width" =~ ^[1-2][0-9][0-9]$ || "$width" -lt 110 || "$width" -gt 200 ]]; then
    echo '货架间距需要 110 到 200 的整数厘米。' >&2; exit 2
  fi
  case "$scene" in
    indoor_empty|indoor_static|indoor_mixed) ;;
    *) echo '仅货架场景可配置间距。' >&2; exit 2 ;;
  esac
fi
neupan_select_profile "$pkg" "${profile:-v3}" ""
if [[ -n "${NEUPAN_ACTIVATE:-}" ]]; then
  source "$NEUPAN_ACTIVATE"
elif [[ -f "$root/build/activate.bash" ]]; then
  source "$root/build/activate.bash"
elif [[ -f "$root/ws/devel/setup.bash" ]]; then
  source /opt/ros/noetic/setup.bash
  source "$root/ws/devel/setup.bash"
fi
if [[ "${ROS_VERSION:-}" != 1 ]] || [[ "$(readlink -f "$(rospack find neupan_cpp_ros1)")" != "$pkg" ]]; then
  printf 'Load the ROS1 environment built from this workspace or set NEUPAN_ACTIVATE.\n' >&2
  exit 1
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p "${NEUPAN_RESULT_ROOT:-$HOME}"
out="$(mktemp -d "${NEUPAN_RESULT_ROOT:-$HOME}/neupan_indoor_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
printf 'Results %s\n' "$out"
scenes=("$scene")
if [[ "$scene" == all ]]; then
  scenes=(corridor square crossing reversal occlusion gate blocked opposing indoor_static indoor_mixed indoor_triple)
fi
status=0
for name in "${scenes[@]}"; do
  scenario="$pkg/config/scenario_dynamic_$name.yaml"
  if [[ -n "$width" ]]; then
    kind="${name#indoor_}"
    python3 "$pkg/test/validate_indoor_widths.py" --prepare-only --widths "$width" --kinds "$kind" --output "$out/fixtures"
    scenario="$out/fixtures/${kind}_${width}.yaml"
  fi
  python3 "$pkg/test/validate_dynamic_ros.py" \
    --scenario "$scenario" \
    --config "$config" --output "$out/$name" --seconds 135 "${args[@]}" || status=1
done
if compgen -G "$out/*/verification.json" >/dev/null; then
  python3 "$pkg/tools/export_dynamic_replay.py" "$out" --output "$out/replay.html"
fi
exit "$status"
