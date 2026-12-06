#!/usr/bin/env bash
set -uo pipefail
cd "$HOME/work/neupan_fw_mini_hardware_update_20261028"
status=0
NEUPAN_DRIVER_WS="$HOME/work/mvp_ws" NEUPAN_JOBS=2 bash neupan_cpp_ros1/tools/build_hardware.sh > "$HOME/neupan_hardware_results/dual_update_20261124/build.log" 2>&1 || status=$?
python3 - "$status" <<'END'
from pathlib import Path
import json,sys
(Path.home()/'neupan_hardware_results/dual_update_20261124/build_exit.json').write_text(json.dumps(dict(exit_code=int(sys.argv[1])))+'\n')
END
exit "$status"
