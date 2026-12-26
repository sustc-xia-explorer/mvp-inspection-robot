#!/usr/bin/env python3
"""Run the 2861 offline showcase or the nine-case regression, one case at a time."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import mkdtemp

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
DEMO = {
    'B_crossing_v400_s19': 'matched',
    'B_opposing_v800_s19': 'matched',
    'weave_42': 'speed',
    'arcade_201': 'composite',
    'market20_80': 'composite',
    'plaza20_207': 'composite',
}
CASES = {**DEMO, 'C_triple_stay_gap1000_s07': 'matched',
         'C_triple_stay_gap1200_s07': 'matched', 'B_reversal_v200_s42': 'matched'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, default=ROOT/'build/2861')
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument('--case', choices=CASES)
    choice.add_argument('--demo', action='store_true', help='run only the six showcase cases')
    args = parser.parse_args()
    directory = args.build.resolve()
    backend = directory/'neupan_ros1_sim_backend'
    profile = HERE/'2861.yaml'
    tests = directory/'offline/test'
    if not backend.is_file() or not tests.is_dir():
        parser.error('Build sim/2861 first, or specify --build')
    env = os.environ.copy()
    env.setdefault('NEUPAN_STOP_FILE', str(ROOT/'STOP_SIMULATION'))
    for key in ('NEUPAN_TRACK_TRACE', 'NEUPAN_QP_TRACE', 'NEUPAN_OPT_TRACE', 'NEUPAN_OSQP_VERBOSE'):
        env.pop(key, None)
    selected = [args.case] if args.case else list(DEMO if args.demo else CASES)
    dest = directory/'results'
    dest.mkdir(exist_ok=True)
    out = Path(mkdtemp(prefix='run-', dir=dest))
    print('Results:', out, flush=True)
    passed = 0
    for name in selected:
        if Path(env['NEUPAN_STOP_FILE']).exists():
            sys.exit('Simulation paused')
        mode = CASES[name]
        tool = 'composite_v11/suite.py' if mode == 'composite' else 'tune_v11/matrix.py'
        cmd = [sys.executable, '-B', tests/tool, backend, profile, out/name]
        if mode != 'composite':
            cmd.append(mode)
        cmd.extend(['--finite', '--capture', '-j', '1', '--cases', name])
        status = subprocess.run(cmd, env=env).returncode
        report = out/name/'summary.json'
        if status not in (0, 1) or not report.exists():
            sys.exit(f'{name}: validator failed (exit {status})')
        row, = json.loads(report.read_text())
        if row.get('error') or (row.get('name') or row.get('case')) != name:
            sys.exit(f'{name}: invalid result')
        passed += int(row['passed'])
        log = out/name/name/'backend.log'
        with log.open() as stream:
            released = sum(bool(json.loads(line[6:])['departure_allowed'])
                           for line in stream if line.startswith('FRAME '))
        print(f'{name}: arrived={row["arrived"]}, departure_frames={released}', flush=True)
    print(f'Strict passes: {passed}/{len(selected)}')
    return int(passed != len(selected))


if __name__ == '__main__':
    sys.exit(main())
