#!/bin/bash
# First invocation creates the frozen sequence file. For a second host copy it
# into the output directory *before* running this script (no ROS master needed).
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
pkg="$(cd "$here/../.." && pwd)"
out="$(realpath -m "${1:?usage: reproduce.sh NEW_OUTPUT_DIRECTORY}")"
mkdir -p "$out"; cd "$out"
exec 9>"$out/benchmark.lock"; flock -n 9
test ! -e main && test ! -e static_f04 && test ! -e static_v7 || exit 2
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
export LD_LIBRARY_PATH="$HOME/.local/neupan-noetic/lib:${LD_LIBRARY_PATH:-}"
py="${NEUPAN_PYTHON:-python3}"
bash "$here/build.sh" "$pkg" >compile.log 2>&1 || { tail -25 compile.log; exit 1; }
exe=$PWD/build_compare/neupan_ros1_sim_backend
f04="$pkg/test/data/fw_mini_speed_v11_ipc_sim.yaml"
v7="$pkg/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml"
"$py" "$pkg/../tools/check_dune_export.py" --binary "$exe" --config "$f04" --model "$pkg/models/fw_mini.bin" --checkpoint "$pkg/../tools/model/fw_mini/model_5000.pth" --output weight_match.json
for mode in f04 v7;do
  cfg="$f04"; if [[ $mode == v7 ]]; then cfg="$v7"; fi
  "$py" -u "$pkg/test/validate_dual_continuous.py" --binary "$exe" --planner "$cfg" --output "$out/static_$mode" --cases all --timeout 240 --stage-timing --no-plots >"static_$mode.log" 2>&1 || test "$?" = 1
  "$py" -c 'import json,sys; x=json.load(open(sys.argv[1])); assert len(x)==32 and not any("error" in r for r in x);print(sys.argv[1],sum(r["continuous_pass"] for r in x),"/32")' "static_$mode/summary.json"
done
"$py" -u "$here/run.py" --backend "$exe" --output "$out/main" |tee "$out/main.log"
