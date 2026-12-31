#!/usr/bin/env bash
# Explicit full launch powers the factory motors. Arming stays a separate service.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd -P)
cd "$root"
mode="${1-}"
case "$mode" in
    --hardware|--preview) shift; live=1 ;;
    --dry-run|--check-only|--help|-h) live=0 ;;
    *) echo '用法  bash script/start_fw_mini_2861.sh --check-only | --dry-run | --preview | --hardware [--rviz | --no-rviz]'
       echo '实机启动会给电机上电。运动桥接保持禁用，确认现场安全后由操作员单独使能。'
       exit 2 ;;
esac
navigation=(--global-navigation)
for arg in "$@"; do
    case "$arg" in
        --direct-goal) navigation=() ;;
        --dry-run|--check-only) live=0 ;;
    esac
done
if [[ "$live" == 1 ]]; then
    device=$(/usr/bin/python3 -c 'import yaml; print(yaml.safe_load(open("neupan_cpp_ros1/config/fw_mini_ultrasonic.yaml"))["device"])')
    if [[ ! -c "$device" ]]; then echo "未找到超声波串口 $device" >&2; exit 1; fi
    if [[ ! -r "$device" ]]; then
        if [[ $(id -gn) == dialout || $(stat -Lc %G "$device") != dialout ]]; then
            echo "没有串口读取权限 $device" >&2; exit 1
        fi
        # Keep the invoking user. Only this process gets the serial group.
        exec sudo -u "$(id -un)" -g dialout -- "$root/script/start_fw_mini_2861.sh" "$mode" "$@"
    fi
fi
if [[ "$mode" == --preview ]]; then set -- --perception-only "$@"; fi
exec /usr/bin/python3 "$root/script/fw_mini_bringup.py" "${navigation[@]}" --aligned-2861 \
    --activate "$root/build/ros2861/activate.bash" "$@"
