#!/usr/bin/env bash
# Do not load a grid, global planner or saved map.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd -P)
case "${1-}" in
    --hardware|--preview|--check-only|--dry-run)
        exec "$here/start_fw_mini_2861.sh" "$@" --direct-goal ;;
    *) echo '用法  ./script/start_fw_mini_2861_direct.sh --check-only | --dry-run | --preview | --hardware [--rviz]'
       echo '直接避障使用 FAST-LIO 实时定位。--hardware 会给电机上电，运动需手动使能。'
       [[ "${1-}" == --help || "${1-}" == -h ]] || exit 2 ;;
esac
