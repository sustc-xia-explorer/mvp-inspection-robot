#!/usr/bin/env bash
# roslaunch prefix. Only our nodes use the private Python and native TF modules.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd -P)
rt="$root/runtime"
py="$rt/py310"
cpp="$rt/local_runtime"
export FW2861_PYTHONPATH="${PYTHONPATH-}" FW2861_LD="${LD_LIBRARY_PATH-}"
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONPATH PYTHONSTARTUP PYTHONUSERBASE
export PYTHONHOME="$py" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 OMP_NUM_THREADS=1
exec "$cpp/ld-linux-x86-64.so.2" --inhibit-cache --library-path "$py/lib:$cpp:$rt/ros310" \
    "$py/bin/python3.10" -B -S -c '
import os, pathlib, runpy, sys
root = pathlib.Path(sys.argv[1])
sys.argv = sys.argv[2:]
# Prefer the installed source over catkin relay stubs and their system shebang.
script = pathlib.Path(sys.argv[0])
pkg = root / "neupan_cpp_ros1" / "scripts"
if script.name in ("fw_mini_2861.py","fw_mini_fusion.py","fw_mini_ultrasonic_cloud.py",
                   "fw_mini_global_planner.py","saved_map_navigation.py","fastlio_grid_map.py",
                   "fw_mini_hardware_bridge.py"):
    script = pkg / script.name
sys.argv[0] = str(script)
rt = root / "runtime"
os.environ.pop("PYTHONHOME")
os.environ["LD_LIBRARY_PATH"] = os.environ.pop("FW2861_LD")
ros = os.environ["PYTHONPATH"] = os.environ.pop("FW2861_PYTHONPATH")
sys.path[0:1] = [str(script.parent), str(pkg), str(rt/"py310/packages"), str(rt/"ros310")]
sys.path.extend(p for p in ros.split(":") if p)
sys.path.append("/usr/lib/python3/dist-packages")
runpy.run_path(str(script), run_name="__main__")
' "$root" "$@"
