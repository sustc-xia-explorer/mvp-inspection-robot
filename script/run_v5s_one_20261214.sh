#!/usr/bin/env bash
# Run one V5S mc012 scenario in a fresh output directory.
# usage: run_v5s_one_20261214.sh <case_name> <new_output_dir>
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
name="${1:?usage: run_v5s_one_20261214.sh <case_name> <new_output_dir>}"
out="${2:?usage: run_v5s_one_20261214.sh <case_name> <new_output_dir>}"
cd "$root"
if [[ -e "$root/STOP_SIMULATION" ]]; then
  echo "STOP_SIMULATION present; refusing to launch." >&2
  exit 3
fi
ensure_fixture() {
  local fixture="$1" target="$root/results_20261214/$1"
  local packaged="$root/docs/validation/$1"
  if [[ ! -f "$target/manifest.json" ]]; then
    if [[ ! -f "$packaged/manifest.json" ]]; then
      echo "missing fixture $fixture" >&2
      exit 4
    fi
    mkdir -p "$target"
    cp -r "$packaged"/. "$target"/
    python3 -I "$root/script/refresh_fixture_manifest_20261214.py" "$target"
  fi
}
if [[ "$name" == V5_* ]]; then
  ensure_fixture fixtures_v5_20261214
  fixture="$root/results_20261214/fixtures_v5_20261214"
  groups="V5"
else
  ensure_fixture fixtures_p15_v5
  fixture="$root/results_20261214/fixtures_p15_v5"
  groups="A,B,C,D"
fi
bash "$root/script/run_indoor_matrix_20261214.sh" \
  --activate build_v5s/activate.bash \
  --fixtures "$fixture" \
  --config "$root/neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v5s_mc012.yaml" \
  --output "$out" --seconds 135 --groups "$groups" --names "$name" --resume
