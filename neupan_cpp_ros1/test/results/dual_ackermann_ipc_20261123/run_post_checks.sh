#!/usr/bin/env bash
set -euo pipefail
root="$HOME/work/neupan_dual_ackermann_sim_20261123"
pkg="$root/neupan_cpp_ros1"
results="$HOME/neupan_sim_results/dual_ackermann_ipc_20261123"
# Wait off the interactive tool thread; compilation must not overlap timing.
for attempt in $(seq 1 240); do
  if grep -q 'checks_complete' "$results/phase.json"; then break; fi
  sleep 5
done
grep -q 'checks_complete' "$results/phase.json"
set +u
source "$HOME/neupan_dual_ackermann_build_20261123/activate.bash"
set -u
cmake --build "$HOME/neupan_dual_ackermann_build_20261123/core" --parallel 2 > "$results/unit_rebuild.log" 2>&1
ctest --test-dir "$HOME/neupan_dual_ackermann_build_20261123/core" --output-on-failure > "$results/ctest_final.log" 2>&1
"$HOME/neupan_dual_ackermann_build_20261123/core/ros1_test_dual_ackermann" > "$results/dual_unit_final.log" 2>&1
python3 -m unittest discover -s "$pkg/test" -p 'test_*.py' -v > "$results/python_final.log" 2>&1
python3 - "$results" <<'PY'
from pathlib import Path
import hashlib,json,sys,subprocess
out=Path(sys.argv[1]);before=json.loads((out/'hardware_files_before.json').read_text())
after={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in before}
report=dict(unchanged=before==after,before=before,after=after)
(out/'hardware_files_after.json').write_text(json.dumps(report,indent=2)+'\n')
assert report['unchanged'],'Original hardware files unexpectedly changed'
print('Original hardware files unchanged')
ps=subprocess.check_output(['ps','-eo','pid,pgid,args'],text=True)
owned=[s for s in ps.splitlines() if 'roslaunch ' in s and 'output:='+str(out) in s and 'python3 -' not in s]
(out/'cleanup_check.json').write_text(json.dumps(dict(owned_virtual_launches_remaining=owned,hardware_started=False),indent=2)+'\n')
assert not owned,'Owned virtual launches remain'
(out/'post_checks_complete.json').write_text(json.dumps(dict(passed=True))+'\n')
PY
