# Source in bash from anywhere inside a checkout, without sourcing a hardware workspace.
P=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
U=$P/test/tune_v11
E=$P/test/results/v11_tuning_20261221
B=$E/builds/local/neupan_ros1_sim_backend
F=$P/test/data/fw_mini_speed_v11_ipc_sim.yaml
STALL=bar_auto_180,random_14891,corridor_forward,corridor_return
BENDS=bar_wrap_above,hard_90_walled,hard_90_double,open_side,short_acute_zigzag,open_forward
export LD_LIBRARY_PATH="$HOME/.local/neupan-noetic/lib:${LD_LIBRARY_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
derive_profile() {
 local label=$1 base=$2;shift 2
 if [[ $base != /* ]]; then base="$E/profiles/$base.yaml"; fi
 python3 "$U/profile.py" "$base" "$E/profiles/$label.yaml" "$@"
}
run_static_trial() {
 local label=$1 cases=${2:-$STALL} workers=${3:-4} profile=${4:-$1}
 python3 -u "$U/static.py" "$B" "$E/profiles/$profile.yaml" "$E/local/$label" --cases "$cases" -j "$workers" >"$E/local/$label.log" 2>&1 || { test $? = 1 && test -s "$E/local/$label/summary.json" || { tail "$E/local/$label.log";return 2; }; }
 cat "$E/local/$label.log"
}
rebuild_trial() {
 local label=$1
 bash "$U/build.sh" "$E/builds/local" "${2:-}" > "$E/builds/$label.log" 2>&1 || { tail -24 "$E/builds/$label.log"; return 1; }
 tail -n 3 "$E/builds/$label.log"
}
run_matrix_trial() {
 local label=$1 cfg=$2 mode=$3 jobs=$4
 shift 4
 if [[ $cfg != /* ]]; then cfg="$E/profiles/$cfg.yaml"; fi
 python3 -u "$U/matrix.py" "$B" "$cfg" "$E/local/$label" "$mode" -j "$jobs" "$@" >"$E/local/$label.log" 2>&1 || { test $? = 1 && test -s "$E/local/$label/summary.json" || { tail "$E/local/$label.log";return 2; }; }
 grep -E 'FAIL|Passed' "$E/local/$label.log" || true
}
RISK=B_reversal_v800_s07,B_reversal_v600_s07,B_square_v200_s07,C_triple_stay_gap800_s07,B_occlusion_v800_s07,B_occlusion_v600_s07,V5_pass_gap1500_s07,V5_stop_gap1500_s07,D_stay_d04_s07,B_gate_v200_s07,B_crossing_v200_s07
SPEED=near_7,stay_7,reversal_7,cross20_7,block_7,farhold_7,weave_7
REPEAT=B_occlusion_v600_s07,B_reversal_v200_s42,B_reversal_v400_s42,B_reversal_v800_s07,C_triple_stay_gap1000_s42,C_triple_stay_gap1200_s42,C_triple_stay_gap800_s42,D_stay_d03_s42,D_stay_d05_s42,B_square_v200_s07,V5_pass_gap1500_s07,V5_stop_gap1500_s07
CORNER=short_acute_zigzag,hard_90_walled,hard_90_double,hard_90_open,bar_wrap_above,random_14891,corridor_forward,open_forward
MOVES=reversal_7,reversal_19,reversal_42,near_7,cross20_7,cross40_7,block_7,opposing_7
EXTRA=3,11,27,37,53,71,89,97
CHALLENGE=$(python3 -c 'import sys;print(",".join(n+"_"+s for n in "reversal near block stay cross20 cross40 mixed opposing faropp farhold".split() for s in sys.argv[1].split(",")))' "$EXTRA")
SIM="$P/test/data/fw_mini_speed_v11_f04_indoor_sim.yaml"

# Deliberately disjoint from seeds in the retained validators.
MORE_SEEDS=101,107,113,127,139,149,157,167,173,181,193,199
MORE_CASES=$(python3 -c 'import sys;print(",".join(n+"_"+s for n in "near block reversal faropp opposing stay mixed cross20 cross40 farhold".split() for s in sys.argv[1].split(",")))' "$MORE_SEEDS")
EDGE_SEEDS=$(seq -s, 200 239)
EDGE_CASES=$(python3 -c 'print(",".join(k+"_"+str(i) for k in ("near","reversal") for i in range(200,240)))')
