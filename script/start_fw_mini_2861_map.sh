#!/usr/bin/env bash
# Build without CAN. Only use a map explicitly saved or selected by the operator.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd -P)
mode=${1-}
if [[ $# -gt 0 ]]; then shift; fi
for arg in "$@"; do
    case "$arg" in
        --direct-goal|--saved-map|--global-navigation)
            echo "地图入口不接受 $arg" >&2; exit 2 ;;
    esac
done
case "$mode" in
    --build)
        exec "$here/start_fw_mini_2861.sh" --preview --build-map "$@" ;;
    --save)
        if [[ $# != 0 ]]; then echo '--save 单独使用' >&2; exit 2; fi
        set +u
        source "$here/../build/ros2861/activate.bash"
        exec "$here/python_2861.sh" "$here/save_fw_mini_2861_map.py" ;;
    --hardware|--preview|--check-only|--dry-run)
        exec "$here/start_fw_mini_2861.sh" "$mode" --saved-map "$@" ;;
    *) echo '建图  ./script/start_fw_mini_2861_map.sh --build --rviz'
       echo '在另一个终端保存  ./script/start_fw_mini_2861_map.sh --save'
       echo '加载  ./script/start_fw_mini_2861_map.sh --check-only | --dry-run | --preview | --hardware [--map-file 地图.yaml] [--rviz]'
       echo '默认加载上次用 --save 保存的地图。--hardware 会给电机上电，定位后仍需手动使能。'
       [[ "$mode" == --help || "$mode" == -h ]] || exit 2 ;;
esac
