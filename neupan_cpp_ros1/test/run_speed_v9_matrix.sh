#!/usr/bin/env bash
# Offline only. Run one case at a time and retain every log on failure.
set -euo pipefail
test_dir="$(cd "$(dirname "$0")" && pwd)"
config="$test_dir/data/fw_mini_speed_v9_sim.yaml"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export LD_LIBRARY_PATH="$HOME/.local/neupan-noetic/lib:${LD_LIBRARY_PATH:-}"

aligned=$(cd "$test_dir" && python3 - <<'PY'
from validate_traffic_matrix import corpus
names = [k for k in corpus() if k.startswith(('B_', 'C_', 'D_'))]
assert len(names) == 117
print(','.join(names))
PY
)
if [[ ${1:-} == --list ]]; then
    printf '%s\n' "$aligned" | tr ',' '\n'
    exit 0
fi
if [[ $# != 2 || ! -x $1 || -e $2 ]]; then
    echo "Usage: $0 /path/to/neupan_ros1_sim_backend NEW_OUTPUT_DIRECTORY" >&2
    exit 2
fi
backend="$(realpath "$1")"
out="$(realpath -m "$2")"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/neupan-v9-${UID}.lock"
flock -n 9 || { echo "V9 matrix already running" >&2; exit 3; }
mkdir "$out"
status=0
run_suite() {
    local name=$1 code
    shift
    echo "Starting $name"
    nice -n 10 python3 "$@" --output "$out/$name" 2>&1 | tee "$out/$name.log" || {
        code=$?
        # The validators return 1 on a failed gate. Preserve the complete matrix
        # in that case, but stop on interruption or a missing result.
        if [[ $code != 1 || ! -s $out/$name/summary.json ]]; then exit "$code"; fi
        status=1
    }
}
common=(--backend "$backend" --config "$config")
run_suite original "$test_dir/validate_traffic_matrix.py" "${common[@]}" --cases all
run_suite aligned "$test_dir/validate_traffic_matrix.py" "${common[@]}" --aligned --cases "$aligned"
run_suite speed "$test_dir/validate_speed.py" "${common[@]}" --seeds 7,19,42
run_suite static "$test_dir/validate_dual_continuous.py" --binary "$backend" --planner "$config" --cases all --no-plots
python3 "$test_dir/audit_traffic_results.py" "$out"/{original,aligned,speed,static} --full --output "$out"
python3 "$test_dir/export_speed_matrix.py" "$out"/{speed,original,aligned,static} --metrics "$out/metrics.json" --output "$out/replay.html"
exit "$status"
