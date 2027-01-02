#!/usr/bin/env python3
"""Recreate a private, pinned 2861 runtime on the reference Ubuntu 22.04 host.

Never install libraries globally. Only deploy a bundle that passes all checks.
"""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import tempfile

SYSTEM = Path('/usr/lib/x86_64-linux-gnu')
DIST = Path('/usr/lib/python3/dist-packages')
# Preserve the order of the manifest used for the 644 simulations.
PY_LIBS = """libblas.so.3 liblapack.so.3 libbz2.so.1.0 libcrypto.so.3 libssl.so.3
libexpat.so.1 libffi.so.8 libgfortran.so.5 liblzma.so.5 libmvec.so.1 libquadmath.so.0
libyaml-0.so.2 libz.so.1 libuuid.so.1 libmpdec.so.3 libreadline.so.8 libtinfo.so.6
libpthread.so.0 libdl.so.2 libutil.so.1 librt.so.1""".split()
RUN = '''#!/bin/sh
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd -P)
RT="$HERE/../local_runtime"
unset LD_PRELOAD LD_LIBRARY_PATH PYTHONSTARTUP PYTHONUSERBASE
export PYTHONHOME="$HERE" PYTHONPATH="$HERE/packages" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
exec "$RT/ld-linux-x86-64.so.2" --inhibit-cache --library-path "$HERE/lib:$RT" "$HERE/bin/python3.10" -S "$@"
'''


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def manifest(base, files, dest, expected):
    dest.write_text("".join(f"{digest(p)}  {p.relative_to(base)}\n" for p in files))
    if digest(dest) != expected:
        raise RuntimeError(f"Different runtime {dest.name} {digest(dest)}")


def bundle(root, args):
    cpp = root/'local_runtime'
    ros = root/'ros310'
    py = root/'py310'
    cpp.mkdir()
    (ros/'tf2_py').mkdir(parents=True)
    (py/'lib').mkdir(parents=True)
    (py/'bin').mkdir()
    for n in ('libc.so.6','libgcc_s.so.1','libstdc++.so.6','libm.so.6','libyaml-cpp.so.0.7','ld-linux-x86-64.so.2'):
        shutil.copy(SYSTEM/n, cpp/n)
    for n in ('libOsqpEigen.so', 'libosqp.so'):
        shutil.copy(args.prefix/'lib'/n, cpp/n)
    shutil.copy(args.backend, cpp/'neupan_ros1_sim_backend')
    manifest(cpp, sorted(cpp.iterdir()), root/'cpp.sha256',
             'c48292fb5546045c181b58f507dd0a822426c8fe4fc3b9b98e1c62334d18adff')
    if args.field_backend:
        if digest(args.field_backend) != '578073cf14d71949d6d8dd31eaa96974c636abc541566ed38425f41253e6e34c':
            raise RuntimeError('Different field backend')
        shutil.copy(args.field_backend,cpp/'neupan_ros1_field_backend')
    tf = args.ros_root/'lib/python3/dist-packages/tf2_py'
    for name in ('__init__.py','_tf2.cpython-310-x86_64-linux-gnu.so'):
        shutil.copy(tf/name, ros/'tf2_py'/name)
    for n in ('libtf2.so.2d','librostime.so.1d'):
        shutil.copy(args.ros_root/'lib/x86_64-linux-gnu'/n, ros/n)
    for n in ('libpython3.10.so.1.0','libconsole_bridge.so.1.0','libsqlite3.so.0'):
        shutil.copy(SYSTEM/n, ros/n)
    shutil.copy(DIST/'netifaces.cpython-310-x86_64-linux-gnu.so', ros)
    manifest(root, sorted(p for p in ros.rglob('*') if p.is_file()), root/'ros310.sha256',
             'cdf5c8109142872a1b31cc1ddb3f968006c22e2d6fd52cbd3798d218f72e6f8b')
    files = []
    def add(src, path):
        target = py/path
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(src, target)
        files.append(target)
    add('/usr/bin/python3.10', 'bin/python3.10')
    for lib in PY_LIBS:
        add(SYSTEM/lib, 'lib/'+lib)
    for folder, sub in [(Path('/usr/lib/python3.10'), 'lib/python3.10')] + [
            (DIST/package, 'packages/'+package) for package in ('scipy','numpy','yaml')]:
        for p in sorted(folder.rglob('*'), key=lambda f: f.as_posix()):
            rel = p.relative_to(folder)
            if (p.is_file() and p.suffix in ('.py','.so','.dat','.npz') and
                    not {'tests','test','__pycache__','tkinter','venv','sitecustomize.py'}.intersection(rel.parts)):
                add(p, Path(sub)/rel)
    add(DIST/'decorator.py', 'packages/decorator.py')
    runner = py/'run-python'
    runner.write_text(RUN)
    runner.chmod(0o700)
    manifest(py, files+[runner], py/'SHA256SUMS',
             '5bab3dc743abb7968a2487d46055a75dbd4ddc4bf821695887cbedd43df7b350')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--backend', required=True, type=Path)
    p.add_argument('--field-backend', type=Path, help='Map anchored executable for real FW-mini navigation')
    p.add_argument('--ros-root', type=Path, required=True, help="ROS 1 Python 3.10 package prefix")
    p.add_argument('--prefix', type=Path, default=Path.home()/'.local/neupan-noetic')
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    os.umask(0o077)
    if args.out.exists():
        p.error('destination exists')
    with tempfile.TemporaryDirectory(dir=args.out.parent) as scratch:
        root = Path(scratch)/'runtime'
        root.mkdir()
        bundle(root, args)
        root.rename(args.out)
    print('Verified', args.out)
