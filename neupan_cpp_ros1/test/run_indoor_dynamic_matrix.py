#!/usr/bin/env python3
"""Run the indoor matrix strictly serially, one simulation and one flock at a time.

The user's hard constraint is one simulation on the whole IPC.  This runner
never uses a process pool.  Each case is wrapped as

    flock -x -w <wait> $HOME/work/neupan_indoor_20261214/exclusive.lock \
        timeout --signal=INT --kill-after=20 <case timeout> python3 validator ...

so compilation and simulation cannot overlap.  Status is written atomically
after every case, and --resume skips cases whose verification.json exists.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parent
LOCK = Path(os.environ.get('NEUPAN_EXCLUSIVE_LOCK', ROOT / 'exclusive.lock'))
STOP = Path(os.environ.get('NEUPAN_STOP_FILE', ROOT / 'STOP_SIMULATION'))


def atomic_json(path, data):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n')
    tmp.replace(path)


def select(manifest, groups, kinds, names, seeds):
    out = []
    for case in manifest:
        if groups and case['group'] not in groups:
            continue
        if kinds and case['kind'] not in kinds:
            continue
        if seeds and int(case['seed']) not in seeds:
            continue
        if names and case['name'] not in names:
            continue
        out.append(case)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixtures', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=135.0)
    parser.add_argument('--case-timeout', type=float, default=220.0)
    parser.add_argument('--groups', default='')
    parser.add_argument('--kinds', default='')
    parser.add_argument('--names', default='')
    parser.add_argument('--seeds', default='')
    parser.add_argument('--no-bag', action='store_true')
    parser.add_argument('--fixed-speed', action='store_true')
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    if not args.fixtures.is_dir():
        parser.error('missing fixtures directory')
    manifest = json.loads((args.fixtures / 'manifest.json').read_text())
    groups = {x.strip().upper() for x in args.groups.split(',') if x.strip()}
    kinds = {x.strip() for x in args.kinds.split(',') if x.strip()}
    names = {x.strip() for x in args.names.split(',') if x.strip()}
    seeds = {int(x) for x in args.seeds.split(',') if x.strip()}
    cases = select(manifest, groups, kinds, names, seeds)
    if not cases:
        parser.error('no cases selected')
    root = args.output.resolve()
    if root.exists() and any(root.iterdir()) and not args.resume:
        parser.error('output directory is not empty; use a new directory or --resume')
    root.mkdir(parents=True, exist_ok=True)
    (root / 'logs').mkdir(exist_ok=True)
    status_path = root / 'matrix_status.json'
    status = dict(started=time.strftime('%Y-%m-%dT%H:%M:%S'), lock=str(LOCK),
                  config=str(args.config), fixtures=str(args.fixtures),
                  seconds=args.seconds, bag=not args.no_bag,
                  jobs=1, cases=[], current=None)
    atomic_json(status_path, status)
    planned = [case['name'] for case in cases]
    (root / 'cases_order.json').write_text(json.dumps(planned, indent=2) + '\n')
    if args.dry_run:
        print('\n'.join(planned))
        return 0
    started_all = time.monotonic()
    failures = 0
    for index, case in enumerate(cases, 1):
        if STOP.exists():
            status['aborted'] = 'STOP_SIMULATION present: %s' % STOP
            atomic_json(status_path, status)
            print('ABORT', status['aborted'], flush=True)
            return 3
        name = case['name']
        run_dir = root / 'runs' / name
        log_path = root / 'logs' / (name + '.log')
        if args.resume and (run_dir / 'verification.json').is_file():
            status['cases'].append(dict(name=name, status='skipped_existing',
                                        run_dir=str(run_dir)))
            atomic_json(status_path, status)
            continue
        if run_dir.exists():
            if args.resume:
                stamp = time.strftime('%Y%m%d_%H%M%S')
                archived = run_dir.parent / ('%s.incomplete_%s' % (name, stamp))
                run_dir.rename(archived)
                status.setdefault('archived_incomplete', []).append(
                    dict(name=name, from_=str(run_dir), to=str(archived)))
                atomic_json(status_path, status)
                print('ARCHIVE incomplete %s -> %s' % (run_dir, archived),
                      flush=True)
            else:
                parser.error('run directory already exists: %s' % run_dir)
        command = [
            'flock', '-x', '-w', '7200', str(LOCK),
            'timeout', '--signal=INT', '--kill-after=20', str(args.case_timeout),
            sys.executable, str(PACKAGE / 'test/validate_indoor_dynamic_ros.py'),
            '--scenario', case['scenario'], '--config', str(args.config),
            '--output', str(run_dir), '--seconds', str(args.seconds),
            '--label', name]
        if args.no_bag:
            command.append('--no-bag')
        if args.fixed_speed:
            command.append('--fixed-speed')
        status['current'] = dict(name=name, index=index, total=len(cases),
                                 command=command, started=time.strftime('%Y-%m-%dT%H:%M:%S'))
        atomic_json(status_path, status)
        begin = time.monotonic()
        with log_path.open('w') as log:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            try:
                rc = process.wait(timeout=args.case_timeout + 60)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
                rc = -9
        elapsed = time.monotonic() - begin
        record = dict(name=name, status='ok' if rc == 0 else 'failed', rc=rc,
                      duration_s=elapsed, run_dir=str(run_dir), log=str(log_path),
                      finished=time.strftime('%Y-%m-%dT%H:%M:%S'))
        verification = run_dir / 'verification.json'
        if verification.is_file():
            try:
                result = json.loads(verification.read_text())
                record.update(success=result.get('success'), passed=result.get('passed'),
                              pipeline_passed=result.get('pipeline_passed'),
                              arrived=result.get('arrived_signal'),
                              qp_failures=result.get('qp_failures'),
                              min_clearance=result.get('world', {}).get(
                                  'min_true_clearance'))
            except Exception as exc:  # noqa: BLE001
                record['verification_error'] = '%s: %s' % (type(exc).__name__, exc)
        status['cases'].append(record)
        status['current'] = None
        status['failures'] = failures + (1 if rc != 0 else 0)
        status['last_finished'] = record
        status['elapsed_total_s'] = time.monotonic() - started_all
        atomic_json(status_path, status)
        failures = status['failures']
        print('[%d/%d] %s rc=%d %.1fs' % (index, len(cases), name, rc, elapsed), flush=True)
    status['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S')
    status['elapsed_total_s'] = time.monotonic() - started_all
    status['failures'] = sum(1 for c in status['cases']
                             if c.get('status') == 'failed')
    atomic_json(status_path, status)
    print('DONE cases=%d failures=%d elapsed=%.1fs' %
          (len(cases), status['failures'], status['elapsed_total_s']), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
