#!/usr/bin/env bash
# One foreground supervisor; no terminal multiplexer or extra pip dependencies.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec /usr/bin/python3 "$script_dir/fw_mini_bringup.py" "$@"
