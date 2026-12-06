#!/usr/bin/env bash
set -euo pipefail
root="$HOME/work/neupan_dual_ackermann_sim_20261123"
pkg="$root/neupan_cpp_ros1"
results="$HOME/neupan_sim_results/dual_ackermann_ipc_20261123"
set +u
source "$HOME/neupan_dual_ackermann_build_20261123/activate.bash"
set -u
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
run_check() {
  local name="$1"
  shift
  python3 - "$results" "$name" <<'PY'
from pathlib import Path
import json,sys,time
(Path(sys.argv[1])/'phase.json').write_text(json.dumps(dict(phase=sys.argv[2],time=time.time()))+'\n')
PY
  local status=0
  "$@" > "$results/$name.log" 2>&1 || status=$?
  python3 - "$results" "$name" "$status" <<'PY'
from pathlib import Path
import json,sys
(Path(sys.argv[1])/(sys.argv[2]+'_exit.json')).write_text(json.dumps(dict(exit_code=int(sys.argv[3])))+'\n')
PY
  return "$status"
}
run_check ros1_hard90_v11 python3 "$pkg/test/ros1_dual_ackermann_test.py" \
  --scenario "$results/core/maps/hard_90_open_scenario.yaml" --output "$results/ros1_hard90_v11" --timeout 180
run_check ros1_corridor_v11 python3 "$pkg/test/ros1_dual_ackermann_test.py" \
  --output "$results/ros1_corridor_v11" --timeout 300
python3 - "$pkg" "$results" <<'PY'
import sys,yaml
from pathlib import Path
pkg,out=map(Path,sys.argv[1:]);s=yaml.safe_load((pkg/'config/scenario_corridor.yaml').read_text())
s.update(map_file=str(pkg/'config/maps/corridor_fw_mini.yaml'),default_goal=[4.25,-.65])
(out/'omni_same_endpoints.yaml').write_text(yaml.safe_dump(s,sort_keys=False))
PY
run_check ros1_omni_corridor python3 "$pkg/test/ros1_dual_ackermann_test.py" \
  --config "$pkg/config/profiles/ros1/fw_mini_omni_light_turn_v2.yaml" \
  --scenario "$results/omni_same_endpoints.yaml" --allow-omni-baseline \
  --output "$results/ros1_omni_corridor" --timeout 180
run_check core_v11 python3 "$pkg/test/validate_dual_ackermann.py" --binary "$NEUPAN_OMNI_CORE_BINARY" --output "$results/core_v11" --timeout 360 --no-plots
run_check shared_replay_v11 python3 "$pkg/test/benchmark_shared_inputs.py" --binary "$NEUPAN_OMNI_CORE_BINARY" --output "$results/shared_replay_v11"
run_check render_core_v11 python3 "$pkg/test/report_dual_ackermann.py" "$results/core_v11" --record-local-host --execution-site ipc
run_check render_core python3 "$pkg/test/report_dual_ackermann.py" "$results/core" --record-local-host --execution-site ipc
run_check history python3 "$root/collect_history.py"
printf '{"phase":"checks_complete"}\n' > "$results/phase.json"
