#!/usr/bin/env bash
# V7B serial queues: BLOCK 3 seeds then all 12 B_opposing, new node 5f97b4bb...
set -uo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
mkdir -p results_20261215
config="neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml"
if [[ -e STOP_SIMULATION ]]; then
  echo "ABORT STOP_SIMULATION present before v7b_block" >&2
  exit 3
fi
check_collisions() {
  local label="$1"
  python3 -I -c '
import glob,json,sys
label=sys.argv[1]
bad=[]; files=[]
for kind in ("metrics.json","verification.json"):
    files += glob.glob("results_20261215/%s/runs/*/%s" % (label, kind))
seen=set()
for p in files:
    d=json.load(open(p))
    if "world" in d and isinstance(d["world"],dict):
        c=d["world"].get("collision_count",0)
    else:
        c=d.get("collision_count", 1 if d.get("collision") else 0)
    if c and p not in seen:
        bad.append((p,c)); seen.add(p)
print("%s_COLLISIONS_OR_FLAGS" % label.upper(), bad)
sys.exit(1 if bad else 0)
' "$label"
}
echo "=== V7B BLOCK start $(date '+%F %T') PID=$$"
bash script/run_indoor_matrix_20261214.sh \
  --activate build_v7/activate.bash \
  --fixtures results_20261214/fixtures_block_hold_20261214 \
  --config "$config" \
  --output results_20261215/v7b_block \
  --seconds 135 \
  > results_20261215/v7b_block_console.log 2>&1
rc_block=$?
echo "=== V7B BLOCK end $(date '+%F %T') rc=$rc_block"
if [[ -e STOP_SIMULATION ]]; then
  echo "ABORT STOP_SIMULATION present after v7b_block" >&2
  exit 3
fi
if ! check_collisions v7b_block; then
  echo "ABORT collision detected in v7b_block" >&2
  exit 5
fi
for _ in 1 2 3 4 5 6 7 8 9 10; do
  g="$(python3 -I ipc_guard.py --check 2>/dev/null || true)"
  if [[ "$g" == "{}" ]]; then break; fi
  sleep 2
done
if [[ -e STOP_SIMULATION ]]; then
  echo "ABORT STOP_SIMULATION present before v7b_opp" >&2
  exit 3
fi
echo "=== V7B OPP start $(date '+%F %T')"
bash script/run_indoor_matrix_20261214.sh \
  --activate build_v7/activate.bash \
  --fixtures results_20261214/fixtures_p15_v5 \
  --config "$config" \
  --output results_20261215/v7b_opp \
  --seconds 135 \
  --groups B --kinds opposing \
  > results_20261215/v7b_opp_console.log 2>&1
rc_opp=$?
echo "=== V7B OPP end $(date '+%F %T') rc=$rc_opp"
if ! check_collisions v7b_opp; then
  echo "COLLISION detected in v7b_opp" >&2
  exit 5
fi
if [[ $rc_block -ne 0 || $rc_opp -ne 0 ]]; then
  echo "V7B_QUEUE_NONZERO block=$rc_block opp=$rc_opp"
fi
echo "=== V7B queues complete $(date '+%F %T')"
