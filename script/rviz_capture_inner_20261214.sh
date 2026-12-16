#!/usr/bin/env bash
# Runs inside xvfb-run: one RViz validation case plus periodic screenshots.
set -o pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
out="$1" scenario="$2" config="$3" label="$4" activate="$5"
cd "$root"
source "$root/$activate"
python3 -u "$root/neupan_cpp_ros1/test/validate_indoor_dynamic_ros.py" \
  --scenario "$scenario" --config "$config" --output "$out" \
  --seconds 135 --rviz --label "$label" >"$out.validator.log" 2>&1 &
vp=$!
sleep 2
mkdir -p "$out/shots"
i=0
while kill -0 "$vp" 2>/dev/null; do
  i=$((i + 1))
  if ((i > 32)); then
    break
  fi
  sleep 5
  python3 -I "$root/script/xvfb_screenshot.py" \
    "$out/shots/shot_$(printf '%02d' "$i").png" \
    >>"$out.capture.log" 2>&1 || true
done
wait "$vp"
rc=$?
echo "validator_rc=$rc shots=$i" | tee -a "$out.capture.log"
exit "$rc"
