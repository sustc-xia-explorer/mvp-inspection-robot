#!/bin/bash
# Recompute tables from two complete offline runs and the preserved F04 history.
set -euo pipefail
source "$(dirname "$0")/env.sh"
local_run=${1:-"$E/final/candidate245"}
ipc_run=${2:-"$E/ipc/candidate245/evidence"}
dest=${3:-"$P/../docs/validation/v11_f04_20261221"}
baseline="$E/baseline"
for f in "$local_run"/paced/summary.json "$ipc_run"/paced/summary.json \
  "$baseline"/{static,matched}/summary.json "$E"/diagnostics/245/qp.csv; do
  test -s "$f" || { echo "Missing evidence $f" >&2; exit 2; }
done
mkdir -p "$dest"
python3 "$U/audit.py" baseline "$baseline" --out "$dest"
for host in local ipc;do
  if [[ $host == local ]];then root="$local_run";else root="$ipc_run";fi
  python3 "$U/audit.py" "$host" "$root" --out "$dest"
  python3 "$U/geometry_audit.py" "$host" "$root" --out "$dest"
done
python3 "$U/compare_hosts.py" "$local_run" "$ipc_run" --baseline "$baseline" --out "$dest"
python3 "$U/case_tables.py" --out "$dest"
python3 "$U/history.py" "$local_run" "$ipc_run" --baseline "$baseline" --out "$dest"
python3 "$U/corpus_audit.py" "$local_run" "$ipc_run" --out "$dest"
python3 "$U/actuator_audit.py" "$local_run" "$ipc_run" --out "$dest"
python3 "$U/interactions.py" "$local_run" "$ipc_run" --out "$dest"
python3 "$U/smoothness.py" "$local_run" "$ipc_run" --baseline "$baseline" --out "$dest"
python3 "$U/zero_speed.py" --out "$dest"
python3 "$U/summary_tables.py" --out "$dest"
python3 "$U/archive.py" --diagnostics "$E/diagnostics/245" --out "$dest"
python3 "$U/parameters.py" --profile "$local_run/static/planner.yaml" --out "$dest"
python3 "$U/check_compat.py" "$E/compatibility/245" --out "$dest/compat.csv"
if [[ -s "$E/compatibility/245_v2/after/original/summary.json" ]]; then
  python3 "$U/check_compat.py" "$E/compatibility/245_v2/after" --v2 \
    --baseline "$E/compatibility/245_v2/before" --out "$dest/compat_v2.csv"
fi
if [[ -s "$ipc_run/ipc_scans.csv" ]]; then
  cp "$ipc_run/ipc_scans.csv" "$dest/"
fi
if [[ -d "$E/check_samples/candidate245" ]]; then
  python3 "$U/holdout.py" --local "$local_run" --out "$dest"
fi
python3 "$U/brief.py" --local "$local_run" --ipc "$ipc_run" --baseline "$baseline" \
  --tables "$dest" --out "$dest/brief.html"
python3 "$U/replay.py" --local "$local_run" --ipc "$ipc_run" --baseline "$baseline" \
  --historical-ipc "$P/test/results/neupan_benchmark_20261221/ipc/static_f04" --out "$dest"
if [[ -s "$dest/../NEUPAN_V11_F04_INDOOR_20261222.md" ]]; then
  python3 "$U/reader.py" --out "$dest"
fi
python3 "$U/dashboard.py" --src "$dest" --out "$dest"
