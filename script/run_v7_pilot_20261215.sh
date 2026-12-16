#!/usr/bin/env bash
# V7 pilot: serial BLOCK hold 3 seeds, then serial opposing 3 hard cases.
set -uo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
mkdir -p results_20261215
config="neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml"
if [[ -e STOP_SIMULATION ]]; then
  echo "ABORT STOP_SIMULATION present before BLOCK" >&2
  exit 3
fi
echo "=== V7 BLOCK start $(date '+%F %T') PID=$$"
bash script/run_indoor_matrix_20261214.sh \
  --activate build_v7/activate.bash \
  --fixtures results_20261214/fixtures_block_hold_20261214 \
  --config "$config" \
  --output results_20261215/v7_block \
  --seconds 135 \
  > results_20261215/v7_block_console.log 2>&1
rc_block=$?
echo "=== V7 BLOCK end $(date '+%F %T') rc=$rc_block"
if [[ -e STOP_SIMULATION ]]; then
  echo "ABORT STOP_SIMULATION present after BLOCK" >&2
  exit 3
fi
if python3 -I -c '
import glob,json,sys
bad=[]
for p in glob.glob("results_20261215/v7_block/runs/*/metrics.json"):
    m=json.load(open(p))
    if m.get("collision") or m.get("collision_count",0)>0:
        bad.append(p)
print("V7_BLOCK_COLLISIONS", bad)
sys.exit(1 if bad else 0)
'; then
  :
else
  echo "ABORT collision detected in BLOCK queue" >&2
  exit 5
fi
# Ensure the queue process is fully gone before starting the next queue.
for _ in 1 2 3 4 5 6 7 8 9 10; do
  g="$(python3 -I ipc_guard.py --check 2>/dev/null || true)"
  if [[ "$g" == "{}" ]]; then break; fi
  sleep 2
done
if [[ -e STOP_SIMULATION ]]; then
  echo "ABORT STOP_SIMULATION present before opposing probe" >&2
  exit 3
fi
echo "=== V7 OPP probe start $(date '+%F %T')"
bash script/run_indoor_matrix_20261214.sh \
  --activate build_v7/activate.bash \
  --fixtures results_20261214/fixtures_p15_v5 \
  --config "$config" \
  --output results_20261215/v7_opp_probe \
  --seconds 135 \
  --groups B --kinds opposing \
  --names B_opposing_v200_s07,B_opposing_v200_s42,B_opposing_v400_s42 \
  > results_20261215/v7_opp_probe_console.log 2>&1
rc_opp=$?
echo "=== V7 OPP probe end $(date '+%F %T') rc=$rc_opp"
if python3 -I -c '
import glob,json,sys
bad=[]
for p in glob.glob("results_20261215/v7_opp_probe/runs/*/metrics.json"):
    m=json.load(open(p))
    if m.get("collision") or m.get("collision_count",0)>0:
        bad.append(p)
print("V7_OPP_PROBE_COLLISIONS", bad)
sys.exit(1 if bad else 0)
'; then
  :
else
  echo "ABORT collision detected in opposing probe queue" >&2
  exit 5
fi
if [[ $rc_block -ne 0 || $rc_opp -ne 0 ]]; then
  echo "V7_PILOT_QUEUE_NONZERO block=$rc_block opp=$rc_opp"
fi
echo "=== V7 pilot queues complete $(date '+%F %T')"
