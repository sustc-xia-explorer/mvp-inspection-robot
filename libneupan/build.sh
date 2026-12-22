#!/usr/bin/env bash
# Export a trained rectangular DUNE model with its original dimensions.
set -euo pipefail
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
  echo "Usage: bash libneupan/build.sh CHECKPOINT.pth OUTPUT.bin LENGTH WIDTH [WHEELBASE] [EDGE_DIM]"
  exit 0
fi
if (( $# < 4 || $# > 6 )); then
  echo "Expected 4 to 6 arguments. See bash libneupan/build.sh --help." >&2
  exit 2
fi
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$here/tools/export_dune_weights.py" "$@"
