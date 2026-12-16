#!/usr/bin/env bash
# Run the remaining 129 V5S mc012 cases (A/B/C/D minus the 3 0.8m opposing stress cases).
# Works in a fresh copy: missing fixtures are restored from docs/validation and
# their manifest paths/hashes are refreshed to the local absolute paths.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
out="${1:?usage: run_v5s_remaining_129_20261214.sh <new_output_dir>}"
cd "$root"
if [[ -e "$root/STOP_SIMULATION" ]]; then
  echo "STOP_SIMULATION present; refusing to launch." >&2
  exit 3
fi
ensure_fixture() {
  local name="$1" target="$root/results_20261214/$1"
  local packaged="$root/docs/validation/$1"
  if [[ ! -f "$target/manifest.json" ]]; then
    if [[ ! -f "$packaged/manifest.json" ]]; then
      echo "missing fixture $name both in results_20261214 and docs/validation" >&2
      exit 4
    fi
    mkdir -p "$target"
    cp -r "$packaged"/. "$target"/
    python3 -I "$root/script/refresh_fixture_manifest_20261214.py" "$target"
  fi
}
ensure_fixture fixtures_p15_v5
names="$(python3 -I - "$root/results_20261214/fixtures_p15_v5/manifest.json" <<'PY'
import json, sys
manifest = json.load(open(sys.argv[1]))
excluded = {'C_mixed_opposing_gap800_v040_s07',
            'C_mixed_opposing_gap800_v040_s19',
            'C_mixed_opposing_gap800_v040_s42'}
names = [c['name'] for c in manifest if c['name'] not in excluded]
assert len(names) == 129, len(names)
print(','.join(names))
PY
)"
exec bash "$root/script/run_indoor_matrix_20261214.sh" \
  --activate build_v5s/activate.bash \
  --fixtures "$root/results_20261214/fixtures_p15_v5" \
  --config "$root/neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v5s_mc012.yaml" \
  --output "$out" --seconds 135 --groups A,B,C,D --names "$names" --resume
