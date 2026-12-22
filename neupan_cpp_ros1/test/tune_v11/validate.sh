#!/bin/bash
# Standalone simulation. No ROS, transport, vehicle bridge or driver is used.
# Usage: JOBS=1 bash test/tune_v11/validate.sh OUTPUT [suite] [case,...]
# Suites: static matched aligned original speed lag lag-speed paced all
# Also extra, more, edge, phase, fine, alternate, dense, blind, lateral with optional -lag.
set -euo pipefail
source "$(dirname "$0")/env.sh"
if [[ -e "$P/../STOP_SIMULATION" ]]; then echo "STOP_SIMULATION present" >&2; exit 3; fi
out=$(realpath -m "${1:?Supply a new result directory}")
suite=${2:-all}
names=${3:-all}
jobs=${JOBS:-1}
profile=${SIM_PROFILE:-$SIM}
resume=${RESUME:-0}
[[ $jobs =~ ^[1-9][0-9]*$ && $out != / ]]
[[ $resume == 0 || $resume == 1 ]]
if [[ $suite == all && $names != all ]]; then echo "Select a single suite for a case list" >&2; exit 2; fi
mkdir -p "$out"
exec 8>"$out/.validation.lock"
flock -n 8 || { echo "This result directory already has a writer" >&2; exit 2; }
if [[ -n ${NEUPAN_BACKEND:-} ]]; then
  bin=$NEUPAN_BACKEND
else
  bash "$U/build.sh" "$out/build" test 2>&1 |tee "$out/build.log"
  bin="$out/build/neupan_ros1_sim_backend"
fi
test -x "$bin"
test -s "$profile"
bin=$(realpath "$bin")
profile=$(realpath "$profile")
cd "$P"
# Only resume the exact suite command, planner, model and test tools.
# Retain interrupted files as evidence and rerun the interrupted group.
fingerprint=$(sha256sum "$bin" "$profile" models/fw_mini.bin \
  "$U"/{env.sh,validate.sh,resume.py,phase_check.py,matrix.py,static.py,scene_clocks.py} \
  test/{validate_dual_ackermann,validate_dual_continuous,validate_live_avoidance,validate_speed,validate_traffic_matrix,stress_omni_navigation,core_showcase}.py \
  test/data/dual_rolling_recorded.json scripts/{dual_ackermann_plant,dual_ackermann_global,dynamic_obstacles,grid_astar,planar_kinematics,rviz_sim,simulation_test}.py)
single_suite() {
  local kind=$1 mode=$1 dir=$out/$1 cases=$names parallel=$jobs
  local -a args=(--capture)
  case "$kind" in
    static|matched|speed|original|aligned) ;;
    lag) mode=matched; args+=(--finite);;
    lag-speed) mode=speed; args+=(--finite);;
    extra|extra-lag)
      mode=extra; args+=(--seeds "$EXTRA")
      if [[ $cases == all ]]; then cases="$CHALLENGE"; fi
      if [[ $kind == extra-lag ]]; then args+=(--finite); fi;;
    more|more-lag)
      mode=extra; args+=(--seeds "$MORE_SEEDS")
      if [[ $cases == all ]]; then cases="$MORE_CASES"; fi
      if [[ $kind == more-lag ]]; then args+=(--finite); fi;;
    edge|edge-lag)
      mode=extra; args+=(--seeds "$EDGE_SEEDS")
      if [[ $cases == all ]]; then cases="$EDGE_CASES"; fi
      if [[ $kind == edge-lag ]]; then args+=(--finite); fi;;
    phase|phase-lag|fine|fine-lag|alternate|alternate-lag|dense|dense-lag|blind|blind-lag|lateral|lateral-lag)
      mode=phase
      if [[ $kind == *-lag ]]; then args+=(--finite); fi
      if [[ $cases != all ]]; then args+=(--only "$cases"); fi
      case "${kind%-lag}" in
        phase) ;;
        fine) args+=(--cases cross40,cross60,cross80,occlusion,mixed
                     --offsets 100,300,500,700,900,1100,1300,1400);;
        alternate) args+=(--cases cross40,cross60,cross80,occlusion,mixed
                     --seeds 11,37,71,113,149,181
                     --offsets 150,350,550,750,950,1050,1150,1250,1350,1450);;
        dense) args+=(--cases occlusion --seeds 7,19,42,37,149
                     --offsets 700,800,900,1000,1050,1100,1150,1200,1250,1300,1350,1400,1450,1500,1550,1600,1700);;
        blind) args+=(--cases occlusion --seeds 251,269,281,293,313,337,359,373,389,401
                     --offsets 475,625,775,925,1075,1225,1375,1525,1675,1825,1975);;
        lateral) args+=(--cases cross60 --seeds 7,19,42,886,866,11
                     --offsets 400,500,600,650,700,750,800,850,900,950,1000,1050,1100,1150,1200,1250,1300,1400);;
      esac;;
    paced)
      mode=matched; parallel=1; args=(--paced)
      if [[ $cases == all ]]; then
        cases=B_reversal_v800_s07,C_mixed_cross_gap800_v040_s07,V5_stop_gap1500_s07
      fi;;
    *) echo "Unknown suite $kind" >&2; exit 2;;
  esac
  local -a cmd=(python3 -u "$U/matrix.py" "$bin" "$profile" "$dir" "$mode")
  if [[ $kind == static ]];then cmd=(python3 -u "$U/static.py" "$bin" "$profile" "$dir");fi
  if [[ $mode == phase ]]; then
    cmd=(python3 -u "$U/phase_check.py" "$bin" "$profile" "$dir")
  else
    cmd+=(--cases "$cases")
  fi
  cmd+=(-j "$parallel" "${args[@]}")
  local command_text backup file previous=''
  command_text=$(printf '%q ' "${cmd[@]}")
  if [[ -e "$dir" || -e "$dir.log" || -e "$dir.command" ]]; then
    if [[ $resume != 1 || ! -s "$dir.inputs" || ! -s "$dir.command" ||
        $(cat "$dir.inputs") != "$fingerprint" || $(cat "$dir.command") != "$command_text" ]]; then
      echo "Existing result or changed inputs $dir" >&2
      exit 2
    fi
    if [[ -s "$dir/summary.json" && -s "$dir.rc" && $(cat "$dir.rc") =~ ^[01]$ ]]; then
      if [[ $(cat "$dir.rc") == 1 ]]; then failed=1; fi
      echo "Completed $kind, retained"
      return
    fi
    mkdir -p "$out/interrupted"
    backup=$(mktemp -d "$out/interrupted/$kind.XXXXXXXX")
    for file in "$dir" "$dir".{command,inputs,log,rc}; do
      if [[ -e "$file" ]]; then mv "$file" "$backup/"; fi
    done
    previous="$backup/$kind"
  fi
  printf '%s\n' "$fingerprint" >"$dir.inputs"
  printf '%s\n' "$command_text" >"$dir.command"
  if [[ -n "$previous" && -s "$previous/versions.json" && "$kind" != paced ]]; then
    python3 "$U/resume.py" "$previous" "$dir"
    cmd+=(--resume)
    printf '%q ' "${cmd[@]}" > "$previous/../resumed.command"
  fi
  echo "Starting $kind with $parallel workers"
  local code=0
  "${cmd[@]}" >"$dir.log" 2>&1 || code=$?
  echo "$code" > "$dir.rc"
  if [[ $code -gt 1 || ! -s "$dir/summary.json" ]]; then tail -25 "$dir.log" >&2; exit 2; fi
  python3 "$U/compare.py" "$dir"
  if ((code!=0)); then failed=1; fi
}
failed=0
if [[ $suite == all ]];then
  for group in static matched speed aligned original lag lag-speed \
    {extra,more,edge,phase,fine,alternate,dense,blind,lateral}{,-lag} paced;do single_suite "$group"; done
else
  single_suite "$suite"
fi
# Preserve the legacy failure status even when functional navigation succeeds.
exit "$failed"
