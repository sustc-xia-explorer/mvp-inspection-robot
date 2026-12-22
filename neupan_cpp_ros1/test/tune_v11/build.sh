#!/bin/bash
set -euo pipefail
p=$(cd "$(dirname "$0")/../.." && pwd)
d=${1:?Pass build directory}
export LD_LIBRARY_PATH="$HOME/.local/neupan-noetic/lib:${LD_LIBRARY_PATH:-}"
mkdir -p "$d"
d=$(realpath "$d")
# Restoring a candidate from a snapshot can preserve older mtimes. Rebuild
# all objects on any input change, even if make regards them as up-to-date.
source_hashes() {
  (cd "$p" && find core test/core src/{dynamic_approach,spatial_support,livox_noise_quality}.hpp -type f \
    \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name CMakeLists.txt \) \
    -print0 |LC_ALL=C sort -z |xargs -0 sha256sum)
}
interrupted=0
if [[ -e "$d/sources.sha256.new" ]]; then interrupted=1; fi
source_hashes >"$d/sources.sha256.new"
flags=()
if [[ -e "$d/CMakeCache.txt" ]] && { ((interrupted)) || ! cmp -s "$d/sources.sha256.new" "$d/sources.sha256"; }; then
  flags+=(--clean-first)
fi
cmake -S "$p/core" -B "$d" -DNEUPAN_STAGE_TIMING=ON -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$HOME/.local/neupan-noetic" -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -mtune=native -ffp-contract=off"
cmake --build "$d" -j "${BUILD_JOBS:-4}" --target neupan_ros1_sim_backend "${flags[@]}"
sha256sum "$d/neupan_ros1_sim_backend"
if [[ "${2:-}" == test ]];then
 cmake --build "$d" -j "${BUILD_JOBS:-4}"
 (cd "$d" && ctest --output-on-failure)
fi
source_hashes |cmp - "$d/sources.sha256.new"
mv "$d/sources.sha256.new" "$d/sources.sha256"
sha256sum "$d/sources.sha256"
