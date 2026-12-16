#!/usr/bin/env bash
# Export replay.html for every completed V5/V5S run (including pilots/checks).
set -uo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
batch_root="${1:?usage: export_replays_v5_20261214.sh <batch_root>}"
cd "$root"
tool="$root/neupan_cpp_ros1/tools/export_dynamic_replay.py"
count=0
fail=0
for batch in v5_formal_main_stop v5s_final_18 v5_pilot_s07 v5_pilot_stop_s07 \
             v5s_formal_18 v5s_tune_mc012_s07; do
  runs="$batch_root/$batch/runs"
  [[ -d "$runs" ]] || continue
  for run in "$runs"/*; do
    [[ -d "$run" ]] || continue
    [[ -f "$run/verification.json" ]] || continue
    if python3 -I "$tool" "$run" --output "$run/replay.html" \
        >>"$batch_root/replay_export_v5.log" 2>&1; then
      count=$((count + 1))
    else
      fail=$((fail + 1))
      printf 'FAIL %s\n' "$run" >>"$batch_root/replay_export_v5.log"
    fi
  done
done
printf 'v5_replays=%d failures=%d\n' "$count" "$fail"
