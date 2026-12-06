#!/usr/bin/env bash
# FAST-LIO mapping + real-map 4WS A* + NeuPAN local planner, bridge disabled.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$script_dir/start_fw_mini.sh" --global-navigation "$@"
