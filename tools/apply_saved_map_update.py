#!/usr/bin/env python3
"""Install the saved-map payload with backups; preserve field TF and controls.

This utility neither starts ROS nor sends motor commands. Build separately.
"""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import shutil
import sys


PROTECTED = [
    'neupan_cpp_ros1/launch/fw_mini_tf.launch',
    'neupan_cpp_ros1/config/fw_mini_dual_ackermann.yaml',
    'neupan_cpp_ros1/config/fw_mini_dual_ackermann_navigation.yaml',
    'neupan_cpp_ros1/config/fw_mini_perception.yaml',
    'neupan_cpp_ros1/models/fw_mini.bin',
    'neupan_cpp_ros1/scripts/fw_mini_hardware_bridge.py',
    'neupan_cpp_ros1/scripts/hardware_command_guard.py',
    'neupan_cpp_ros1/scripts/dual_ackermann_hardware.py',
]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def install(payload, target, check_only=False):
    payload, target = payload.resolve(), target.expanduser().resolve()
    manifest = json.loads((payload/'manifest.json').read_text())
    files = manifest['files']
    if not (target/'script/fw_mini_bringup.py').is_file():
        raise ValueError('Target is not the existing FW-mini hardware project: '+str(target))
    protected = {name: digest(target/name) for name in PROTECTED}
    for name, expected in files.items():
        relative = Path(name)
        if relative.is_absolute() or '..' in relative.parts or name in PROTECTED:
            raise ValueError('Payload contains a protected/invalid path: '+name)
        if digest(payload/name) != expected:
            raise ValueError('Payload checksum mismatch: '+name)
    cmake = target/'neupan_cpp_ros1/CMakeLists.txt'
    original = cmake.read_text()
    begin = original.find('catkin_install_python(PROGRAMS')
    end = original.find('DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})', begin)
    if begin < 0 or end < 0:
        raise ValueError('Cannot find the existing Python installation block')
    missing = [s for s in ('scripts/map_bundle.py', 'scripts/saved_map_navigation.py')
               if s not in original[begin:end]]
    modified = original[:end]+(' '.join(missing)+'\n  ' if missing else '')+original[end:]
    if check_only:
        print('CHECK PASS: %d payload files; field TF, motion/perception parameters and bridge files excluded.' % len(files))
        return
    backup = target.parent/('neupan_saved_map_backup_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir()
    names = list(files)+['neupan_cpp_ros1/CMakeLists.txt']
    existed = {name: (target/name).exists() for name in names}
    for name in names:
        if existed[name]:
            dest = backup/name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(target/name, dest)
    try:
        for name in files:
            dest = target/name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(payload/name, dest)
        cmake.write_text(modified)
        if any(digest(target/name) != expected for name, expected in protected.items()):
            raise ValueError('Protected file changed during update')
        (backup/'update.json').write_text(json.dumps(dict(target=str(target), protected=protected,
            files=files, existed=existed), indent=2)+'\n')
    except Exception:
        for name in names:
            if existed[name]:
                shutil.copy2(backup/name, target/name)
            else:
                (target/name).unlink(missing_ok=True)
        raise
    print('Installed map persistence update. Backup: '+str(backup))
    print('Field TF, DUNE model, motion/perception parameters and bridge files retained byte-for-byte.')
    print('Next: rebuild this project with neupan_cpp_ros1/tools/build_hardware.sh; no ROS process was started.')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--payload', type=Path, default=Path(__file__).resolve().parent/'payload')
    p.add_argument('--target', type=Path, required=True)
    p.add_argument('--check-only', action='store_true')
    a = p.parse_args()
    try:
        install(a.payload, a.target, a.check_only)
    except (OSError, ValueError, KeyError) as exc:
        print('Update failed: '+str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
