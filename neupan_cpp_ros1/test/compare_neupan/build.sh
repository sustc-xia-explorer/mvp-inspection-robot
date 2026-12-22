#!/bin/bash
set -eo pipefail
export LD_LIBRARY_PATH="$HOME/.local/neupan-noetic/lib:${LD_LIBRARY_PATH:-}"
p=${1:-"$PWD/neupan_cpp_ros1"}
cmake -S "$p/core" -B build_compare -DNEUPAN_STAGE_TIMING=ON -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$HOME/.local/neupan-noetic" -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -mtune=native -ffp-contract=off"
cmake --build build_compare -j 4
(cd build_compare && ctest --output-on-failure)
sha256sum build_compare/neupan_ros1_sim_backend
