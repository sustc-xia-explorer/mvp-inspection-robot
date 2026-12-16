#!/usr/bin/env bash
# One command for the complete V5S mc012 147-case matrix (18 meeting + 129 remaining).
# Missing fixtures are restored from docs/validation with refreshed manifests.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
outroot="${1:?usage: run_v5s_full_147_20261214.sh <new_output_root>}"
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
ensure_fixture fixtures_v5_20261214
ensure_fixture fixtures_p15_v5
config="$root/neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v5s_mc012.yaml"
bash "$root/script/run_indoor_matrix_20261214.sh" \
  --activate build_v5s/activate.bash \
  --fixtures "$root/results_20261214/fixtures_v5_20261214" \
  --config "$config" --output "$outroot/v5s_final_18" \
  --seconds 135 --groups V5 --resume
if [[ -e "$root/STOP_SIMULATION" ]]; then
  echo "STOP_SIMULATION present; stopping." >&2
  exit 3
fi
bash "$root/script/run_v5s_remaining_129_20261214.sh" "$outroot/v5s_remaining_129"
